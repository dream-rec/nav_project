import math
from typing import Optional

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, DurabilityPolicy
from tf2_ros import TransformBroadcaster

from .ekf_core import DynamicFusionEKF, extract_pose_2d, yaw_to_quaternion


class UserEkfFusionNode(Node):
    """ROS 2 node that fuses /Odometry and /amcl_pose topics with a lightweight EKF."""

    def __init__(self):
        super().__init__('user_ekf_filter')

        self.declare_parameter('odom_topic', '/Odometry')
        self.declare_parameter('amcl_topic', '/amcl_pose')
        self.declare_parameter('fused_pose_topic', '/user_ekf/pose')
        self.declare_parameter('fused_odom_topic', '/user_ekf/Odometry')
        self.declare_parameter('publish_tf', False)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('pos_uncertainty_scale_factor', 0.1)
        self.declare_parameter('max_amcl_yaw_variance', 0.2)

        self.odom_topic = self.get_parameter('odom_topic').get_parameter_value().string_value
        self.amcl_topic = self.get_parameter('amcl_topic').get_parameter_value().string_value
        self.fused_pose_topic = self.get_parameter('fused_pose_topic').get_parameter_value().string_value
        self.fused_odom_topic = self.get_parameter('fused_odom_topic').get_parameter_value().string_value
        self.map_frame = self.get_parameter('map_frame').get_parameter_value().string_value
        self.base_frame = self.get_parameter('base_frame').get_parameter_value().string_value
        self.publish_tf = self.get_parameter('publish_tf').get_parameter_value().bool_value

        self.pos_uncertainty_scale = self.get_parameter('pos_uncertainty_scale_factor').get_parameter_value().double_value
        self.max_amcl_yaw_variance = self.get_parameter('max_amcl_yaw_variance').get_parameter_value().double_value

        self.ekf: Optional[DynamicFusionEKF] = None
        self.latest_predict_stamp = None

        odom_qos = QoSProfile(
            depth=50,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST)

        amcl_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)

        self.odom_sub = self.create_subscription(
            Odometry, self.odom_topic, self._odom_callback, odom_qos)
        self.amcl_sub = self.create_subscription(
            PoseWithCovarianceStamped, self.amcl_topic, self._amcl_callback, amcl_qos)

        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, self.fused_pose_topic, 10)
        self.odom_pub = self.create_publisher(Odometry, self.fused_odom_topic, 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.get_logger().info(
            f'User EKF fusion node started. Odom: {self.odom_topic}, AMCL: {self.amcl_topic}')

    def _ensure_initialized(self, initial_pose: np.ndarray):
        if self.ekf is None:
            self.ekf = DynamicFusionEKF(initial_pose)
            self.get_logger().info(
                f'EKF initialized at ({initial_pose[0]:.3f}, {initial_pose[1]:.3f}) yaw={math.degrees(initial_pose[2]):.2f} deg')

    def _odom_callback(self, msg: Odometry):
        if self.ekf is None:
            return

        pose = extract_pose_2d(msg.pose.pose.position, msg.pose.pose.orientation)
        predicted = self.ekf.predict(pose)

        if predicted:
            self.latest_predict_stamp = msg.header.stamp
            self._publish_outputs(msg.header.stamp, msg.child_frame_id or self.base_frame)

    def _amcl_callback(self, msg: PoseWithCovarianceStamped):
        pose = extract_pose_2d(msg.pose.pose.position, msg.pose.pose.orientation)
        self._ensure_initialized(pose)

        if self.ekf is None:
            return

        cov = np.array(msg.pose.covariance)
        dist = math.hypot(pose[0] - self.ekf.x[0], pose[1] - self.ekf.x[1])
        updated = self.ekf.update(
            pose,
            cov,
            dist,
            self.pos_uncertainty_scale,
            self.max_amcl_yaw_variance
        )

        if updated:
            self._publish_outputs(msg.header.stamp, self.base_frame)

    def _publish_outputs(self, stamp, child_frame_id: Optional[str]):
        if self.ekf is None or self.pose_pub is None:
            return

        pose_msg = PoseWithCovarianceStamped()
        pose_msg.header.stamp = stamp if stamp is not None else self.get_clock().now().to_msg()
        pose_msg.header.frame_id = self.map_frame

        pose_msg.pose.pose.position.x = float(self.ekf.x[0])
        pose_msg.pose.pose.position.y = float(self.ekf.x[1])
        pose_msg.pose.pose.position.z = 0.0

        _, _, z, w = yaw_to_quaternion(self.ekf.x[2])
        pose_msg.pose.pose.orientation.z = z
        pose_msg.pose.pose.orientation.w = w

        pose_msg.pose.covariance = [0.0] * 36
        pose_msg.pose.covariance[0] = float(self.ekf.P[0, 0])
        pose_msg.pose.covariance[7] = float(self.ekf.P[1, 1])
        pose_msg.pose.covariance[35] = float(self.ekf.P[2, 2])

        self.pose_pub.publish(pose_msg)

        odom_msg = Odometry()
        odom_msg.header = pose_msg.header
        odom_msg.child_frame_id = child_frame_id or self.base_frame
        odom_msg.pose = pose_msg.pose
        self.odom_pub.publish(odom_msg)

        if self.publish_tf:
            tf_msg = TransformStamped()
            tf_msg.header = pose_msg.header
            tf_msg.child_frame_id = self.base_frame
            tf_msg.transform.translation.x = pose_msg.pose.pose.position.x
            tf_msg.transform.translation.y = pose_msg.pose.pose.position.y
            tf_msg.transform.translation.z = 0.0
            tf_msg.transform.rotation = pose_msg.pose.pose.orientation
            self.tf_broadcaster.sendTransform(tf_msg)


def main(args=None):
    rclpy.init(args=args)
    node = UserEkfFusionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

