"""snack_aligner: finds the snack bag under the gripper camera and reports how far the
gripper must move so the bag is centred under the cup.

  sub  /camera/image_raw/compressed  sensor_msgs/CompressedImage  (compressed: true, real webcam -
                                   a 1280x720 raw frame is 2.7 MB and DDS drops most of them)
       /camera/image_raw        sensor_msgs/Image            (compressed: false, Gazebo)
  sub  /camera/camera_info      sensor_msgs/CameraInfo (optional; else hfov parameter)
  sub  /joint_states            sensor_msgs/JointState (z_joint -> lens height above the bags)
  pub  /vision/snack_offset     geometry_msgs/PointStamped  x, y = move gripper by this (m),
                                z = 1.0 when a bag is seen, 0.0 when not
  pub  /vision/aligned          std_msgs/Bool   |dx|,|dy| < tolerance
  pub  /vision/debug_image      sensor_msgs/Image (annotated, max 640 px wide, view in rqt_image_view)
  srv  /vision/learn_floor      std_srvs/Trigger  learn the floor colour (camera over EMPTY floor)

claw_task_manager ALIGN state: read /vision/snack_offset, if not aligned send
move_to(current + offset), wait, repeat (max N tries), then DESCEND.
"""
import math

import cv2

import numpy as np

import rclpy
from rclpy.parameter import Parameter
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, JointState
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from claw_vision.detector import Params, detect, draw, estimate_floor_lab, pixel_to_gripper


class SnackAligner(Node):
    def __init__(self):
        super().__init__('snack_aligner')
        dp = self.declare_parameter
        self.p = Params(
            diff_thresh=dp('diff_thresh', 28.0).value,
            l_weight=dp('l_weight', 0.4).value,
            shadow_margin=dp('shadow_margin', 70.0).value,
            roi=tuple(dp('roi', [0.25, 0.0, 0.75, 1.0]).value),
            min_area_frac=dp('min_area_frac', 0.25).value,
            max_area_frac=dp('max_area_frac', 2.5).value,
            bag_size_m=dp('bag_size_m', 0.10).value,
            split_touching=dp('split_touching', True).value,
        )
        floor = dp('floor_lab', [0.0]).value
        self.p.floor_lab = list(floor) if len(floor) == 3 else []
        self.hfov = math.radians(dp('hfov_deg', 69.0).value)
        self.tol = dp('tolerance', 0.005).value
        # lens height above the bag tops at z_joint = 0, from the URDF: 0.382 + 0.022 - 0.17
        self.h0 = dp('lens_height_at_home', 0.234).value
        self.min_h = dp('min_height', 0.08).value
        self.bias = (dp('bias_x', 0.0).value, dp('bias_y', 0.0).value)
        # false = always use lens_height_at_home (ALIGN runs at z_safe = 0 anyway)
        self.use_js = dp('use_joint_states', True).value
        # true = holder bolted on the OUTSIDE of the arm panel (camera turned 180 deg about Z)
        self.rot180 = dp('rotate_180', False).value
        # extra sign flips if a gantry axis runs the other way than the camera axis
        self.flip_x = dp('flip_x', False).value
        self.flip_y = dp('flip_y', False).value
        # commanded metres per real metre on each gantry axis (1.0 when steps/m in the firmware are right)
        self.scale_x = dp('scale_x', 1.0).value
        self.scale_y = dp('scale_y', 1.0).value
        # median over the last N detections (lights flicker -> the blob edge jumps a few mm)
        self.smooth_n = int(dp('smooth_n', 5).value)
        self.hist, self.miss = [], 0
        self.K = self.D = None
        # change any parameter while running:  ros2 param set /snack_aligner diff_thresh 32.0
        self.add_on_set_parameters_callback(self.on_params)

        self.bridge = CvBridge()
        self.fx = self.fy = None
        self.z = 0.0
        self.last = None
        if dp('compressed', False).value:
            self.create_subscription(CompressedImage, '/camera/image_raw/compressed', self.on_compressed,
                                     qos_profile_sensor_data)
        else:
            self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(JointState, '/joint_states', self.on_js, 10)
        self.pub_off = self.create_publisher(PointStamped, '/vision/snack_offset', 10)
        self.pub_ok = self.create_publisher(Bool, '/vision/aligned', 10)
        self.pub_dbg = self.create_publisher(Image, '/vision/debug_image', 5)
        self.create_service(Trigger, '/vision/learn_floor', self.on_learn)

    def on_info(self, msg):
        if msg.k[0] > 0:                       # calibrated camera (camera_info_url / Gazebo)
            self.fx, self.fy = msg.k[0], msg.k[4]
            self.K = np.array(msg.k, np.float64).reshape(3, 3)
            self.D = np.array(msg.d, np.float64) if len(msg.d) else np.zeros(5)

    def on_params(self, params):
        for prm in params:
            n, v = prm.name, prm.value
            if n in ('diff_thresh', 'l_weight', 'shadow_margin', 'min_area_frac',
                     'max_area_frac', 'bag_size_m', 'split_touching'):
                setattr(self.p, n, v)
            elif n == 'roi':
                self.p.roi = tuple(v)
            elif n == 'floor_lab':
                self.p.floor_lab = list(v) if len(v) == 3 else []
            elif n == 'hfov_deg':
                self.hfov = math.radians(v)
            elif n == 'tolerance':
                self.tol = v
            elif n == 'lens_height_at_home':
                self.h0 = v
            elif n == 'min_height':
                self.min_h = v
            elif n == 'bias_x':
                self.bias = (v, self.bias[1])
            elif n == 'bias_y':
                self.bias = (self.bias[0], v)
            elif n == 'smooth_n':
                self.smooth_n = int(v); self.hist = []
            elif n == 'flip_x':
                self.flip_x = v
            elif n == 'flip_y':
                self.flip_y = v
            elif n == 'scale_x':
                self.scale_x = v
            elif n == 'scale_y':
                self.scale_y = v
            elif n == 'rotate_180':
                self.rot180 = v
            elif n == 'use_joint_states':
                self.use_js = v
                if not v:
                    self.z = 0.0
        return SetParametersResult(successful=True)

    def on_js(self, msg):
        if self.use_js and 'z_joint' in msg.name:
            self.z = msg.position[msg.name.index('z_joint')]

    def on_learn(self, _req, res):
        if self.last is None:
            res.success, res.message = False, 'no image yet'
        else:
            self.p.floor_lab = estimate_floor_lab(self.last, self.p.roi).tolist()
            # keep the parameter in step, so `ros2 param dump` saves the learnt floor
            self.set_parameters([Parameter('floor_lab', Parameter.Type.DOUBLE_ARRAY,
                                           [float(v) for v in self.p.floor_lab])])
            res.success, res.message = True, f'floor Lab = {[round(v) for v in self.p.floor_lab]}'
        return res

    def on_compressed(self, msg):
        img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if img is not None:
            self.process(img, msg.header)

    def on_image(self, msg):
        self.process(self.bridge.imgmsg_to_cv2(msg, 'bgr8'), msg.header)

    def process(self, img, header):
        self.last = img
        h, w = img.shape[:2]
        fx = self.fx or (w / 2) / math.tan(self.hfov / 2)
        fy = self.fy or fx
        height = max(self.h0 + self.z, self.min_h)
        dets, _, _ = detect(img, self.p, fx, height)

        out = PointStamped()
        out.header.stamp = header.stamp
        out.header.frame_id = 'gripper_link'
        aligned, off = False, None
        if dets:
            # camera frame (image right = +x, image up = +y); bias is taught in this frame
            ox, oy = pixel_to_gripper(dets[0], w, h, fx, fy, height, self.K, self.D, self.bias)
            self.miss = 0
            self.hist = (self.hist + [(ox, oy)])[-max(1, self.smooth_n):]
            ox = float(sorted(h[0] for h in self.hist)[len(self.hist) // 2])
            oy = float(sorted(h[1] for h in self.hist)[len(self.hist) // 2])
            # -> gantry axes
            if self.rot180:
                ox, oy = -ox, -oy
            if self.flip_x:
                ox = -ox
            if self.flip_y:
                oy = -oy
            off = (ox * self.scale_x, oy * self.scale_y)
            out.point.x, out.point.y, out.point.z = float(off[0]), float(off[1]), 1.0
            aligned = bool(abs(off[0]) < self.tol and abs(off[1]) < self.tol)
        else:
            self.miss += 1
            if self.miss >= 3:
                self.hist = []
        self.pub_off.publish(out)
        self.pub_ok.publish(Bool(data=aligned))
        if self.pub_dbg.get_subscription_count() > 0:
            dbg = draw(img, dets, self.p, off, aligned)
            if dbg.shape[1] > 640:                    # keep the debug stream small as well
                dbg = cv2.resize(dbg, (640, int(dbg.shape[0] * 640 / dbg.shape[1])), interpolation=cv2.INTER_AREA)
            self.pub_dbg.publish(self.bridge.cv2_to_imgmsg(dbg, 'bgr8', header=header))


def main():
    rclpy.init()
    node = SnackAligner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
