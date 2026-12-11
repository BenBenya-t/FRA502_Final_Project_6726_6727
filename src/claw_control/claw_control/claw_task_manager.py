"""claw_task_manager: runs the auto-mode state machine (task_logic.ClawTask) on ROS 2.

  client  /gantry/move_to (action), /gantry/home, /gripper/command
  sub     /vision/snack_offset (PointStamped), /panel/buttons (UInt8: bit0 start, bit1 stop)
  srv     /claw/pick_at (claw_interfaces/PickAt: col, row of the 3x3 grid) - pick one snack
          /claw/start (Trigger: pick every cell in turn), /claw/stop (Trigger)
  pub     /claw/state (String, latched), /claw/result (String, latched: outcome of the last job),
          /gantry/stop (Empty)

Parameters (config/claw_params.yaml): grid_x [col1, col2, col3], grid_y [row1, row2, row3] = cup-centre
positions of the cells, blocked_cells [col, row, ...] (the chute), drop [x, y] = pivot above the chute,
z_pick, align_tol, align_max_iter, max_attempts, ...
"""
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PointStamped
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Empty, String, UInt8
from std_srvs.srv import Trigger

from claw_control.task_logic import ClawTask, TaskConfig
from claw_interfaces.action import MoveTo
from claw_interfaces.srv import GripperCommand, PickAt


class RosIO:
    """Non-blocking adapter between ClawTask and ROS (futures + callbacks)."""

    def __init__(self, node: Node):
        self.n = node
        self.move = ActionClient(node, MoveTo, '/gantry/move_to')
        self.home_cli = node.create_client(Trigger, '/gantry/home')
        self.grip_cli = node.create_client(GripperCommand, '/gripper/command')
        self.pub_stop = node.create_publisher(Empty, '/gantry/stop', 10)
        node.create_subscription(PointStamped, '/vision/snack_offset', self.on_vision, 10)
        self._move, self._home, self._grip = 'idle', 'idle', 'ok'
        self._grasped = False
        self._goal = None
        self._vision = None

    def now(self):
        return self.n.get_clock().now().nanoseconds * 1e-9

    # ---- motion ----
    def move_to(self, x, y, z):
        self._move = 'running'
        if not self.move.server_is_ready():
            self.n.get_logger().error('/gantry/move_to not available')
            self._move = 'fail'
            return
        goal = MoveTo.Goal(target=Point(x=float(x), y=float(y), z=float(z)))
        self.move.send_goal_async(goal).add_done_callback(self._on_goal)

    def _on_goal(self, fut):
        gh = fut.result()
        if not gh.accepted:
            self.n.get_logger().error('move_to goal rejected')
            self._move = 'fail'
            return
        self._goal = gh
        gh.get_result_async().add_done_callback(self._on_result)

    def _on_result(self, fut):
        r = fut.result()
        self._goal = None
        self._move_msg = r.result.message
        ok = r.status == GoalStatus.STATUS_SUCCEEDED and r.result.success
        if not ok and r.status != GoalStatus.STATUS_CANCELED:
            self.n.get_logger().error(f'move_to failed: {r.result.message}')
        self._move = 'ok' if ok else ('idle' if r.status == GoalStatus.STATUS_CANCELED else 'fail')

    def move_status(self):
        return self._move

    def move_message(self):
        return getattr(self, '_move_msg', '')

    # ---- homing ----
    def home(self):
        self._home = 'running'
        if not self.home_cli.service_is_ready():
            self.n.get_logger().error('/gantry/home not available')
            self._home = 'fail'
            return
        self.home_cli.call_async(Trigger.Request()).add_done_callback(
            lambda f: setattr(self, '_home', 'ok' if f.result().success else 'fail'))

    def home_status(self):
        return self._home

    # ---- gripper ----
    def gripper(self, mode):
        self._grip = 'running'
        if not self.grip_cli.service_is_ready():
            self.n.get_logger().error('/gripper/command not available')
            self._grip = 'fail'
            return
        req = GripperCommand.Request()
        req.mode = GripperCommand.Request.OPEN if mode == 'open' else GripperCommand.Request.CLOSE
        self.grip_cli.call_async(req).add_done_callback(self._on_grip)

    def _on_grip(self, fut):
        r = fut.result()
        self._grasped = bool(r.grasped)
        self._grip = 'ok' if r.success else 'fail'

    def gripper_status(self):
        return self._grip

    def grasped(self):
        return self._grasped

    # ---- vision ----
    def on_vision(self, msg):
        # receive time on THIS node's clock, not the header stamp: the camera may run on another
        # laptop whose clock is not synced with this one
        self._vision = (self.now(),
                        msg.point.x, msg.point.y, msg.point.z > 0.5)

    def vision(self, since):
        v = self._vision
        if v is None or v[0] < since:
            return None
        return v[1], v[2], v[3]

    def stop_all(self):
        if self._goal is not None:
            self._goal.cancel_goal_async()
        self.pub_stop.publish(Empty())
        self._move = 'idle'


class ClawTaskManager(Node):
    def __init__(self):
        super().__init__('claw_task_manager')
        dp = self.declare_parameter
        self.grid_x = list(dp('grid_x', [-0.097, 0.0, 0.097]).value)
        self.grid_y = list(dp('grid_y', [-0.060, 0.028, 0.120]).value)
        bl = dp('blocked_cells', [3, 1]).value
        self.blocked = {(int(bl[i]), int(bl[i + 1])) for i in range(0, len(bl) - 1, 2)}
        self.cells = [(c, r) for r in range(len(self.grid_y), 0, -1) for c in range(1, len(self.grid_x) + 1)
                      if (c, r) not in self.blocked]          # back row first, left to right
        cfg = TaskConfig(
            targets=[self.cell_xy(c, r) for c, r in self.cells],
            drop=tuple(dp('drop', [0.097, -0.0965]).value),
            tcp_offset_y=dp('tcp_offset_y', 0.033).value,
            z_safe=dp('z_safe', 0.0).value,
            z_pick=dp('z_pick', -0.13).value,
            z_drop=dp('z_drop', -0.09).value,
            x_lim=tuple(dp('x_limits', [-0.097, 0.097]).value),
            y_lim=tuple(dp('y_limits', [-0.0965, 0.095]).value),
            max_attempts=dp('max_attempts', 0).value,
            align_tol=dp('align_tol', 0.005).value,
            align_max_iter=dp('align_max_iter', 4).value,
            align_max_shift=dp('align_max_shift', 0.035).value,
            reach_margin=dp('reach_margin', 0.006).value,
            settle=dp('settle', 0.4).value,
            vision_timeout=dp('vision_timeout', 2.0).value,
            use_force_sensor=bool(dp('use_force_sensor', False).value),
            verify_with_camera=bool(dp('verify_with_camera', True).value),
            park_after_job=bool(dp('park_after_job', True).value),
        )
        self.io = RosIO(self)
        self.task = ClawTask(self.io, cfg, log=self.get_logger().info, on_done=self.on_done)
        self.job = 'all cells'
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_state = self.create_publisher(String, '/claw/state', latched)
        self.pub_result = self.create_publisher(String, '/claw/result', latched)
        self.create_service(PickAt, '/claw/pick_at', self.on_pick_at)
        self.create_service(Trigger, '/claw/start', self.on_start)
        self.create_service(Trigger, '/claw/stop', self.on_stop)
        self.create_subscription(UInt8, '/panel/buttons', self.on_buttons, 10)
        self.prev_buttons = 0
        self.last_state = None
        self.create_timer(0.05, self.tick)
        self.get_logger().info(f'grid {len(self.grid_x)}x{len(self.grid_y)}, chute {sorted(self.blocked)} - '
                               'waiting for /claw/pick_at (ros2 run claw_control claw_keyboard)')

    def cell_xy(self, col, row):
        return self.grid_x[col - 1], self.grid_y[row - 1]

    def on_pick_at(self, req, resp):
        c, r = req.col, req.row
        if not (1 <= c <= len(self.grid_x) and 1 <= r <= len(self.grid_y)):
            resp.accepted = False
            resp.message = f'({c},{r}) is outside the grid: col 1-{len(self.grid_x)}, row 1-{len(self.grid_y)}'
        elif (c, r) in self.blocked:
            resp.accepted = False
            resp.message = f'({c},{r}) is the chute - choose another cell'
        elif not self.task.pick(*self.cell_xy(c, r)):
            resp.accepted = False
            resp.message = 'busy - a pick is already running, wait for it to finish'
        else:
            self.job = f'({c},{r})'
            resp.accepted, resp.message = True, f'picking ({c},{r})'
            self.get_logger().info(f'pick request ({c},{r}) -> x {self.cell_xy(c, r)[0]:+.3f} y {self.cell_xy(c, r)[1]:+.3f}')
        return resp

    def on_done(self, stats):
        if stats.get('error'):
            outcome = 'error'
        elif stats.get('stopped'):
            outcome = 'stopped'
        elif stats.get('unreachable'):
            outcome = 'unreachable'
        elif stats['picked'] and not stats['missed'] and not stats['no_snack']:
            outcome = 'picked'
        elif stats['picked']:
            outcome = 'partly'
        elif stats['missed']:
            outcome = 'missed'
        else:
            outcome = 'no_snack'
        text = f'{self.job} {outcome} {stats}'
        self.get_logger().info(f'result: {text}')
        self.pub_result.publish(String(data=text))

    def on_start(self, _req, resp):
        if not self.task.idle():
            resp.success, resp.message = False, f'busy ({self.task.state})'
            return resp
        self.job = 'all cells'
        self.task.start()
        resp.success, resp.message = True, f'picking all {len(self.cells)} cells'
        return resp

    def on_stop(self, _req, resp):
        self.task.stop()
        resp.success, resp.message = True, 'stopping'
        return resp

    def on_buttons(self, msg):
        rising = msg.data & ~self.prev_buttons
        self.prev_buttons = msg.data
        if rising & 0x01 and self.task.idle():
            self.job = 'all cells'
            self.task.start()
        if rising & 0x02:
            self.task.stop()

    def tick(self):
        self.task.step()
        if self.task.state != self.last_state:
            self.last_state = self.task.state
            self.pub_state.publish(String(data=self.task.state))


def main():
    rclpy.init()
    node = ClawTaskManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
