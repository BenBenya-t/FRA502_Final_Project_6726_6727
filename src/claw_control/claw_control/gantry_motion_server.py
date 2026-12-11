"""gantry_motion_server: MoveTo action + home service on top of the hardware topics
(STM32 claw_hw_node, or gz_claw_hw in simulation).

  action /gantry/move_to  claw_interfaces/action/MoveTo   (rejects targets outside the workspace)
  srv    /gantry/home     std_srvs/Trigger
  pub    /gantry/cmd_position Point, /gantry/home_cmd Empty, /gantry/stop Empty
  sub    /joint_states, /gantry/status
"""
import math
import time

import rclpy
from geometry_msgs.msg import Point
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, UInt8
from std_srvs.srv import Trigger

from claw_interfaces.action import MoveTo

NOT_HOMED, IDLE, MOVING, HOMING, ERROR = range(5)


class GantryMotionServer(Node):
    def __init__(self):
        super().__init__('gantry_motion_server')
        dp = self.declare_parameter
        self.lo = dp('workspace_min', [-0.097, -0.0965, -0.13]).value
        self.hi = dp('workspace_max', [0.097, 0.095, 0.0]).value
        self.tol = dp('position_tolerance', 0.002).value
        self.move_timeout = dp('move_timeout', 15.0).value
        self.home_timeout = dp('home_timeout', 30.0).value
        self.stall_time = dp('stall_time', 1.0).value     # s without progress = blocked

        cb = ReentrantCallbackGroup()
        self.pos = [0.0, 0.0, 0.0]
        self.status = NOT_HOMED
        self.saw_homing = False          # set by on_status, so a very short HOMING is never missed
        self.pub_cmd = self.create_publisher(Point, '/gantry/cmd_position', 10)
        self.pub_home = self.create_publisher(Empty, '/gantry/home_cmd', 10)
        self.pub_stop = self.create_publisher(Empty, '/gantry/stop', 10)
        self.create_subscription(JointState, '/joint_states', self.on_js, 10, callback_group=cb)
        self.create_subscription(UInt8, '/gantry/status', self.on_status, 10, callback_group=cb)
        self.create_service(Trigger, '/gantry/home', self.on_home, callback_group=cb)
        self.server = ActionServer(self, MoveTo, '/gantry/move_to', execute_callback=self.execute,
                                   goal_callback=self.on_goal, cancel_callback=lambda _g: CancelResponse.ACCEPT,
                                   callback_group=cb)

    def on_js(self, msg):
        for i, n in enumerate(('x_joint', 'y_joint', 'z_joint')):
            if n in msg.name:
                self.pos[i] = msg.position[msg.name.index(n)]

    def on_status(self, msg):
        self.status = msg.data
        if msg.data == HOMING:
            self.saw_homing = True

    def on_goal(self, goal):
        t = (goal.target.x, goal.target.y, goal.target.z)
        if self.status in (NOT_HOMED, HOMING, ERROR):
            self.get_logger().warn(f'goal rejected: status {self.status} (home first)')
            return GoalResponse.REJECT
        if any(v < lo - 1e-6 or v > hi + 1e-6 for v, lo, hi in zip(t, self.lo, self.hi)):
            self.get_logger().warn(f'goal rejected: {t} outside workspace')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def dist(self, t):
        return math.dist(self.pos, t)

    def execute(self, gh):
        g = gh.request.target
        t = (g.x, g.y, g.z)
        self.pub_cmd.publish(Point(x=g.x, y=g.y, z=g.z))
        t0, seen_moving = time.monotonic(), False
        best, t_prog = float('inf'), t0     # stall detection: no progress for stall_time -> blocked
        fb = MoveTo.Feedback()
        res = MoveTo.Result()
        while rclpy.ok():
            if gh.is_cancel_requested:
                self.pub_stop.publish(Empty())
                gh.canceled()
                res.success, res.message = False, 'canceled'
                break
            if self.status == MOVING:
                seen_moving = True
            d = self.dist(t)
            fb.current_position = Point(x=self.pos[0], y=self.pos[1], z=self.pos[2])
            fb.distance_remaining = float(d)
            gh.publish_feedback(fb)
            if self.status == ERROR:
                gh.abort(); res.success, res.message = False, 'hardware error'
                break
            if self.status == IDLE and d < self.tol and (seen_moving or time.monotonic() - t0 > 0.3):
                gh.succeed(); res.success, res.message = True, 'reached'
                break
            now = time.monotonic()
            if d < best - 0.0005:
                best, t_prog = d, now
            elif d > self.tol and now - t_prog > self.stall_time and now - t0 > self.stall_time:
                # an axis is blocked (e.g. the jaws sit on a bag): stop where we are
                self.pub_stop.publish(Empty())
                gh.abort(); res.success, res.message = False, f'stalled, {d*1000:.1f} mm left'
                break
            if time.monotonic() - t0 > self.move_timeout:
                self.pub_stop.publish(Empty())
                gh.abort(); res.success, res.message = False, f'timeout, {d*1000:.1f} mm left'
                break
            time.sleep(0.05)
        res.final_position = Point(x=self.pos[0], y=self.pos[1], z=self.pos[2])
        return res

    def on_home(self, _req, resp):
        self.saw_homing = False
        self.pub_home.publish(Empty())
        t0 = time.monotonic()
        while time.monotonic() - t0 < self.home_timeout:
            seen = self.saw_homing
            if self.status == ERROR:
                resp.success, resp.message = False, 'hardware error while homing'
                return resp
            if seen and self.status == IDLE:
                resp.success, resp.message = True, 'homed'
                return resp
            # bench firmware (no limit switches): home is instant, the board never reports HOMING,
            # it just goes IDLE with the axes zeroed -> accept that after a short wait
            if (time.monotonic() - t0 > 0.8 and self.status == IDLE
                    and all(abs(p) < 0.002 for p in self.pos)):
                resp.success, resp.message = True, 'homed (instant / bench mode)'
                return resp
            time.sleep(0.05)
        resp.success, resp.message = False, 'homing timeout'
        return resp


def main():
    rclpy.init()
    node = GantryMotionServer()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
