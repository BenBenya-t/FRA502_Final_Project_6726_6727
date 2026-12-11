"""gripper_server: /gripper/command (claw_interfaces/srv/GripperCommand).
Servo has no feedback: publish the angle, wait settle_time.
use_force_sensor True  -> grasped = /gripper/force > grasp_force_threshold (the sim has a force sensor)
use_force_sensor False -> grasped is always True; the task manager checks with the camera instead
                          (real machine: no FSR)."""
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Float32

from claw_interfaces.srv import GripperCommand


class GripperServer(Node):
    def __init__(self):
        super().__init__('gripper_server')
        dp = self.declare_parameter
        self.open_angle = dp('open_angle', 0.45).value
        self.close_angle = dp('close_angle', 0.0).value
        self.settle = dp('settle_time', 0.6).value
        self.thr = dp('grasp_force_threshold', 0.5).value
        self.use_force = bool(dp('use_force_sensor', False).value)
        cb = ReentrantCallbackGroup()
        self.force = 0.0
        self.pub = self.create_publisher(Float32, '/gripper/cmd_angle', 10)
        self.create_subscription(Float32, '/gripper/force', self.on_force, 10, callback_group=cb)
        self.create_service(GripperCommand, '/gripper/command', self.on_cmd, callback_group=cb)

    def on_force(self, msg):
        self.force = msg.data

    def on_cmd(self, req, resp):
        angle = {GripperCommand.Request.OPEN: self.open_angle,
                 GripperCommand.Request.CLOSE: self.close_angle}.get(req.mode, req.angle)
        self.pub.publish(Float32(data=float(angle)))
        time.sleep(self.settle)
        resp.success = True
        resp.force = float(self.force)
        closing = req.mode == GripperCommand.Request.CLOSE
        resp.grasped = closing and (self.force > self.thr if self.use_force else True)
        return resp


def main():
    rclpy.init()
    node = GripperServer()
    ex = MultiThreadedExecutor(num_threads=2)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
