"""gz_claw_hw: stands in for the STM32 claw_hw_node when running in Gazebo.

Same ROS interface as the firmware, so gantry_motion_server / gripper_server /
claw_task_manager run unchanged on top of the simulation:

  sub  /gantry/cmd_position  geometry_msgs/Point  x, y, z = joint targets (m), z: 0 = top, < 0 = down
  sub  /gantry/home_cmd      std_msgs/Empty
  sub  /gantry/stop          std_msgs/Empty
  sub  /gripper/cmd_angle    std_msgs/Float32     jaw opening (rad), 0 = closed
  sub  /joint_states         sensor_msgs/JointState (from Gazebo via ros_gz_bridge)
  pub  /gantry/status        std_msgs/UInt8       0 NOT_HOMED, 1 IDLE, 2 MOVING, 3 HOMING, 4 ERROR
  pub  /gripper/force        std_msgs/Float32     pseudo force: >0 when a closed jaw is blocked by a bag
  pub  /sim/{x,y,z,jaw}_cmd  std_msgs/Float64     ramped set-points -> Gazebo JointPositionControllers

The set-points are ramped at max_speed so the PID controllers in Gazebo see smooth motion,
like the stepper trapezoid profile on the real machine.
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float32, Float64, UInt8

NOT_HOMED, IDLE, MOVING, HOMING, ERROR = 0, 1, 2, 3, 4
AXES = ('x', 'y', 'z')


class GzClawHw(Node):
    def __init__(self):
        super().__init__('gz_claw_hw')
        p = self.declare_parameter
        self.lim = {
            'x': (p('x_min', -0.097).value, p('x_max', 0.097).value),
            'y': (p('y_min', -0.0965).value, p('y_max', 0.095).value),
            'z': (p('z_min', -0.13).value, p('z_max', 0.0).value),
            'jaw': (0.0, p('jaw_max', 0.45).value),
        }
        vxy = p('max_speed_xy', 0.08).value
        self.vmax = {'x': vxy, 'y': vxy,
                     'z': p('max_speed_z', 0.05).value, 'jaw': p('max_speed_jaw', 2.0).value}
        # home = above the chute, same spot as the real machine's bench home
        self.home = {'x': p('home_x', 0.097).value, 'y': p('home_y', -0.0965).value, 'z': 0.0}
        self.start_at_home = p('start_at_home', True).value   # drive to the chute right after spawn
        self.tol = p('position_tolerance', 0.002).value
        self.blocked_tol = p('grasp_blocked_tol', 0.08).value   # rad between jaw cmd and jaw pos
        self.rate = p('rate', 50.0).value

        self.pos = {}                     # measured joint positions
        self.goal = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'jaw': 0.0}
        self.sp = None                    # ramped set-point, initialised from first joint_states
        self.status = NOT_HOMED
        self.homing_stage = 0

        self.pub_cmd = {a: self.create_publisher(Float64, f'/sim/{a}_cmd', 10) for a in AXES + ('jaw',)}
        self.pub_status = self.create_publisher(UInt8, '/gantry/status', 10)
        self.pub_force = self.create_publisher(Float32, '/gripper/force', 10)
        self.create_subscription(Point, '/gantry/cmd_position', self.on_cmd, 10)
        self.create_subscription(Empty, '/gantry/home_cmd', self.on_home, 10)
        self.create_subscription(Empty, '/gantry/stop', self.on_stop, 10)
        self.create_subscription(Float32, '/gripper/cmd_angle', self.on_jaw, 10)
        self.create_subscription(JointState, '/joint_states', self.on_js, 10)
        self.create_timer(1.0 / self.rate, self.step)
        self.get_logger().info('gz_claw_hw ready - send /gantry/home_cmd first')

    # ---------------- callbacks ----------------
    def clamp(self, a, v):
        lo, hi = self.lim[a]
        if v < lo or v > hi:
            self.get_logger().warn(f'{a} target {v:.4f} outside [{lo}, {hi}] - clamped')
        return min(max(v, lo), hi)

    def on_js(self, msg):
        for n, q in zip(msg.name, msg.position):
            key = {'x_joint': 'x', 'y_joint': 'y', 'z_joint': 'z', 'jaw_left_joint': 'jaw'}.get(n)
            if key:
                self.pos[key] = q
        if self.sp is None and len(self.pos) == 4:
            self.sp = dict(self.pos)
            self.goal = dict(self.pos)
            if self.start_at_home:        # like parking the real gripper over the chute by hand
                self.goal.update(x=self.home['x'], y=self.home['y'], z=self.home['z'])

    def on_cmd(self, msg):
        if self.status in (NOT_HOMED, HOMING, ERROR):
            self.get_logger().warn('cmd_position ignored: not homed / homing / error')
            return
        self.goal.update(x=self.clamp('x', msg.x), y=self.clamp('y', msg.y), z=self.clamp('z', msg.z))
        self.status = MOVING

    def on_home(self, _msg):
        # real machine: Z up first, then X/Y to the switches. Here: same order, to the home pose.
        self.goal['z'] = self.home['z']
        self.homing_stage = 0
        self.status = HOMING

    def on_stop(self, _msg):
        # hold where the axes really are: when an axis is blocked the ramped set-point has already
        # run on to the target, and holding the set-point would keep pushing into the obstacle
        if self.sp is not None:
            for a in AXES:
                self.goal[a] = self.sp[a] = self.pos.get(a, self.sp[a])
        if self.status in (MOVING, HOMING):
            self.status = IDLE if self.status == MOVING else NOT_HOMED

    def on_jaw(self, msg):
        self.goal['jaw'] = self.clamp('jaw', float(msg.data))

    # ---------------- 50 Hz loop ----------------
    def step(self):
        if self.sp is None:
            return
        dt = 1.0 / self.rate
        for a in self.goal:
            err = self.goal[a] - self.sp[a]
            stepmax = self.vmax[a] * dt
            self.sp[a] += max(-stepmax, min(stepmax, err))
            self.pub_cmd[a].publish(Float64(data=self.sp[a]))

        settled = all(abs(self.goal[a] - self.pos.get(a, 0.0)) < self.tol for a in AXES)
        if self.status == HOMING:
            if self.homing_stage == 0 and abs(self.pos.get('z', 1) - self.home['z']) < self.tol:
                self.goal['x'], self.goal['y'] = self.home['x'], self.home['y']
                self.homing_stage = 1
            elif self.homing_stage == 1 and settled:
                self.status = IDLE
        elif self.status == MOVING and settled:
            self.status = IDLE

        # pseudo force: jaws told to close but held open by something between them
        jaw_cmd, jaw_pos = self.goal['jaw'], self.pos.get('jaw', 0.0)
        blocked = jaw_cmd < 0.05 and (jaw_pos - jaw_cmd) > self.blocked_tol
        self.pub_force.publish(Float32(data=float(jaw_pos - jaw_cmd) * 10.0 if blocked else 0.0))
        self.pub_status.publish(UInt8(data=self.status))


def main():
    rclpy.init()
    node = GzClawHw()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
