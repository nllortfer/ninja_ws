#!/usr/bin/env python3
import cuvslam
import cv2
import numpy as np
import rclpy
from message_filters import Subscriber, TimeSynchronizer
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformBroadcaster, TransformListener


def matrix(q, t):
    x, y, z, w = q
    m = np.eye(4)
    m[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    m[:3, 3] = t
    return m


def quaternion(r):
    k = np.array([[r[0, 0] - r[1, 1] - r[2, 2], 0, 0, 0],
                  [r[0, 1] + r[1, 0], r[1, 1] - r[0, 0] - r[2, 2], 0, 0],
                  [r[0, 2] + r[2, 0], r[1, 2] + r[2, 1], r[2, 2] - r[0, 0] - r[1, 1], 0],
                  [r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1], r[0, 0] + r[1, 1] + r[2, 2]]]) / 3
    q = np.linalg.eigh(k)[1][:, 3]
    return q if q[3] >= 0 else -q


# camara rectificada: intrinsecos de P, la derecha desplazada el baseline en x
def camera(info, baseline=0.0):
    cam = cuvslam.Camera()
    cam.distortion = cuvslam.Distortion(cuvslam.Distortion.Model.Pinhole)
    cam.size = info.width, info.height
    cam.focal = info.p[0], info.p[5]
    cam.principal = info.p[2], info.p[6]
    cam.rig_from_camera = cuvslam.Pose(rotation=[0, 0, 0, 1], translation=[baseline, 0, 0])
    return cam


def image(msg):
    return np.ascontiguousarray(np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width])


class VisualOdometry(Node):
    def __init__(self):
        super().__init__("visual_odometry")
        self.odom_frame = self.declare_parameter("odom_frame", "odom").value
        self.base_frame = self.declare_parameter("base_frame", "base_footprint").value
        self.pose_covariance = self.declare_parameter("pose_covariance", 0.001).value
        self.twist_covariance = self.declare_parameter("twist_covariance", 0.01).value
        # girando mas rapido que esto (rad/s) se descarta la traslacion: al girar la camara se inventa desplazamiento
        self.rotation_threshold = self.declare_parameter("rotation_threshold", 0.3).value
        self.publish_tf = self.declare_parameter("publish_tf", False).value
        self.debug_image = self.declare_parameter("debug_image", False).value
        self.tf_broadcaster = TransformBroadcaster(self)
        self.debug_publisher = self.create_publisher(Image, "visual_odometry/debug_image", 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tracker = None
        self.previous = None
        self.publisher = self.create_publisher(Odometry, "visual_odometry", 10)
        self.sync = TimeSynchronizer([
            Subscriber(self, Image, "left/image_rect", qos_profile=qos_profile_sensor_data),
            Subscriber(self, CameraInfo, "left/camera_info", qos_profile=qos_profile_sensor_data),
            Subscriber(self, Image, "right/image_rect", qos_profile=qos_profile_sensor_data),
            Subscriber(self, CameraInfo, "right/camera_info", qos_profile=qos_profile_sensor_data),
        ], 10)
        self.sync.registerCallback(self.callback)

    def start(self, left, left_info, right_info):
        try:
            tf = self.tf_buffer.lookup_transform(self.base_frame, left.header.frame_id, rclpy.time.Time())
        except Exception as e:
            self.get_logger().warning(str(e), throttle_duration_sec=2.0)
            return False
        r, t = tf.transform.rotation, tf.transform.translation
        self.base_from_camera = matrix((r.x, r.y, r.z, r.w), (t.x, t.y, t.z))
        self.camera_from_base = np.linalg.inv(self.base_from_camera)
        rig = cuvslam.Rig([camera(left_info), camera(right_info, -right_info.p[3] / right_info.p[0])])
        self.tracker = cuvslam.Tracker(rig, cuvslam.Tracker.OdometryConfig(
            rectified_stereo_camera=True, use_denoising=True, enable_observations_export=self.debug_image, enable_landmarks_export=False))
        return True

    def callback(self, left, left_info, right, right_info):
        if self.tracker is None and not self.start(left, left_info, right_info):
            return
        stamp = left.header.stamp.sec * 10**9 + left.header.stamp.nanosec
        left_image = image(left)
        estimate, _ = self.tracker.track(stamp, [left_image, image(right)])
        if self.debug_image:
            self.publish_debug(left, left_image)
        if estimate.world_from_rig is None:
            self.get_logger().warning("tracking lost", throttle_duration_sec=1.0)
            return
        pose = estimate.world_from_rig.pose
        visual = self.base_from_camera @ matrix(pose.rotation, pose.translation) @ self.camera_from_base
        if self.previous is None:
            self.previous = (stamp, visual)
            self.base = visual
            return
        dt = (stamp - self.previous[0]) * 1e-9
        delta = np.linalg.inv(self.previous[1]) @ visual
        self.previous = (stamp, visual)
        if dt <= 0:
            return
        angular = np.array([delta[2, 1] - delta[1, 2], delta[0, 2] - delta[2, 0], delta[1, 0] - delta[0, 1]]) / (2 * dt)
        if abs(angular[2]) > self.rotation_threshold:
            delta[:3, 3] = 0
        self.base = base = self.base @ delta

        msg = Odometry()
        msg.header.stamp = left.header.stamp
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame
        p = msg.pose.pose
        p.position.x, p.position.y, p.position.z = base[:3, 3]
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = quaternion(base[:3, :3])
        msg.pose.covariance = list(np.diag([self.pose_covariance] * 6).flatten())
        msg.twist.covariance = list(np.diag([self.twist_covariance] * 6).flatten())
        v = msg.twist.twist
        v.linear.x, v.linear.y, v.linear.z = delta[:3, 3] / dt
        v.angular.x, v.angular.y, v.angular.z = angular
        self.publisher.publish(msg)

        if self.publish_tf:
            tf = TransformStamped()
            tf.header = msg.header
            tf.child_frame_id = self.base_frame
            tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = base[:3, 3]
            tf.transform.rotation = p.orientation
            self.tf_broadcaster.sendTransform(tf)

    def publish_debug(self, header_msg, gray):
        debug = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        for o in self.tracker.get_last_observations(0):
            cv2.circle(debug, (int(o.u), int(o.v)), 3, (0, 255, 0), -1)
        msg = Image(header=header_msg.header, height=debug.shape[0], width=debug.shape[1],
                    encoding="bgr8", step=debug.shape[1] * 3, data=debug.tobytes())
        self.debug_publisher.publish(msg)


def main():
    rclpy.init()
    rclpy.spin(VisualOdometry())


if __name__ == "__main__":
    main()
