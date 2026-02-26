#!/usr/bin/env python3
"""
Initial Pose to TF Publisher
只在收到 /initialpose 时计算一次 map->odom，之后持续发布这个固定变换
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from tf2_ros import TransformBroadcaster, Buffer, TransformListener
from tf2_ros import TransformException
import numpy as np
from scipy.spatial.transform import Rotation as R


class InitialPoseToTF(Node):
    def __init__(self):
        super().__init__('initialpose_to_tf')
        
        # 参数
        self.declare_parameter('map_frame_id', 'map')
        self.declare_parameter('odom_frame_id', 'odom')
        self.declare_parameter('base_frame_id', 'base_link')
        
        self.map_frame = self.get_parameter('map_frame_id').get_parameter_value().string_value
        self.odom_frame = self.get_parameter('odom_frame_id').get_parameter_value().string_value
        self.base_frame = self.get_parameter('base_frame_id').get_parameter_value().string_value
        
        # TF相关
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self)
        
        # 存储 map->odom 变换，默认为单位变换
        self.map_to_odom = TransformStamped()
        self.map_to_odom.header.frame_id = self.map_frame
        self.map_to_odom.child_frame_id = self.odom_frame
        self.map_to_odom.transform.rotation.w = 1.0  # 默认单位变换
        
        # 订阅 initialpose（只触发一次计算）
        self.initial_pose_sub = self.create_subscription(
            PoseWithCovarianceStamped,
            '/initialpose',
            self.initial_pose_callback,
            10
        )
        
        # 定时发布 TF (10Hz)
        self.tf_timer = self.create_timer(0.1, self.publish_tf)
        
        self.get_logger().info(
            f'InitialPoseToTF started. Default: identity transform {self.map_frame} -> {self.odom_frame}'
        )
        self.get_logger().info('Waiting for /initialpose to set initial pose...')
    
    def initial_pose_callback(self, msg: PoseWithCovarianceStamped):
        """处理 initialpose 消息，计算一次 map->odom"""
        try:
            # 获取当前的 odom->base_link 变换
            odom_to_base = self.tf_buffer.lookup_transform(
                self.odom_frame,
                self.base_frame,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=1.0)
            )
            
            # 计算 map->odom = map->base * base->odom
            # map->base 来自 initialpose
            # base->odom = (odom->base)^(-1)
            
            # 提取 map->base 的旋转和平移（来自 initialpose）
            q_map_base = [
                msg.pose.pose.orientation.w,
                msg.pose.pose.orientation.x,
                msg.pose.pose.orientation.y,
                msg.pose.pose.orientation.z
            ]
            t_map_base = np.array([
                msg.pose.pose.position.x,
                msg.pose.pose.position.y,
                msg.pose.pose.position.z
            ])
            rot_map_base = R.from_quat([q_map_base[1], q_map_base[2], q_map_base[3], q_map_base[0]])
            
            # 提取 odom->base 的旋转和平移
            q_odom_base = [
                odom_to_base.transform.rotation.w,
                odom_to_base.transform.rotation.x,
                odom_to_base.transform.rotation.y,
                odom_to_base.transform.rotation.z
            ]
            t_odom_base = np.array([
                odom_to_base.transform.translation.x,
                odom_to_base.transform.translation.y,
                odom_to_base.transform.translation.z
            ])
            rot_odom_base = R.from_quat([q_odom_base[1], q_odom_base[2], q_odom_base[3], q_odom_base[0]])
            
            # 计算 base->odom (odom->base 的逆)
            rot_base_odom = rot_odom_base.inv()
            t_base_odom = -rot_base_odom.apply(t_odom_base)
            
            # 计算 map->odom = map->base * base->odom
            rot_map_odom = rot_map_base * rot_base_odom
            t_map_odom = rot_map_base.apply(t_base_odom) + t_map_base
            
            # 转换为四元数
            q_map_odom = rot_map_odom.as_quat()  # [x, y, z, w]
            
            # 更新 map->odom 变换（只更新一次，之后固定）
            self.map_to_odom.transform.translation.x = float(t_map_odom[0])
            self.map_to_odom.transform.translation.y = float(t_map_odom[1])
            self.map_to_odom.transform.translation.z = float(t_map_odom[2])
            self.map_to_odom.transform.rotation.x = float(q_map_odom[0])
            self.map_to_odom.transform.rotation.y = float(q_map_odom[1])
            self.map_to_odom.transform.rotation.z = float(q_map_odom[2])
            self.map_to_odom.transform.rotation.w = float(q_map_odom[3])
            
            self.get_logger().info(
                f'Initial pose set! map->odom: '
                f'x={t_map_odom[0]:.3f}, y={t_map_odom[1]:.3f}, z={t_map_odom[2]:.3f}'
            )
            
        except TransformException as ex:
            self.get_logger().warn(
                f'Could not transform from {self.odom_frame} to {self.base_frame}: {ex}'
            )
            self.get_logger().warn('Using initialpose directly as map->odom (assuming odom=base_link)')
            
            # 如果无法获取 odom->base_link，直接使用 initialpose 作为 map->odom
            self.map_to_odom.transform.translation.x = msg.pose.pose.position.x
            self.map_to_odom.transform.translation.y = msg.pose.pose.position.y
            self.map_to_odom.transform.translation.z = msg.pose.pose.position.z
            self.map_to_odom.transform.rotation = msg.pose.pose.orientation
    
    def publish_tf(self):
        """定时发布 map->odom TF (固定值，不会改变)"""
        self.map_to_odom.header.stamp = self.get_clock().now().to_msg()
        self.tf_broadcaster.sendTransform(self.map_to_odom)


def main(args=None):
    rclpy.init(args=args)
    node = InitialPoseToTF()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()