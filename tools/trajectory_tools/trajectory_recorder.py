#!/usr/bin/env python3
"""
轨迹记录器 - 用于记录 ROS 2 里程计话题并输出 TUM 格式轨迹文件
支持同时记录多个话题（用于 EKF vs 非 EKF 对比）
"""

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
import argparse
import os
from datetime import datetime
import signal
import sys
from typing import Dict


class TrajectoryRecorder(Node):
    """ROS 2 轨迹记录节点，支持同时记录多个话题"""
    
    def __init__(self, topics: list, output_prefix: str):
        super().__init__('trajectory_recorder')
        
        self.output_prefix = output_prefix
        self.recording = True
        self.files: Dict[str, any] = {}
        self.pose_counts: Dict[str, int] = {}
        self.subs_list = []  # 改名避免与 Node 属性冲突
        
        # 为每个话题创建文件和订阅
        for topic in topics:
            # 生成输出文件名
            topic_suffix = topic.replace('/', '_').strip('_')
            output_file = f"{output_prefix}_{topic_suffix}.txt"
            
            # 打开输出文件
            f = open(output_file, 'w')
            f.write("# TUM format: timestamp x y z qx qy qz qw\n")
            f.write(f"# Topic: {topic}\n")
            f.write(f"# Start Time: {datetime.now().isoformat()}\n")
            
            self.files[topic] = {'file': f, 'path': output_file}
            self.pose_counts[topic] = 0
            
            # 创建订阅
            sub = self.create_subscription(
                Odometry,
                topic,
                lambda msg, t=topic: self.odom_callback(msg, t),
                10
            )
            self.subs_list.append(sub)
            
            self.get_logger().info(f"订阅话题: {topic} -> {output_file}")
        
        self.get_logger().info("按 Ctrl+C 停止记录")
    
    def odom_callback(self, msg: Odometry, topic: str):
        """里程计回调函数"""
        if not self.recording:
            return
        
        # 获取时间戳
        timestamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        
        # 获取位姿
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        z = msg.pose.pose.position.z
        qx = msg.pose.pose.orientation.x
        qy = msg.pose.pose.orientation.y
        qz = msg.pose.pose.orientation.z
        qw = msg.pose.pose.orientation.w
        
        # 写入文件
        line = f"{timestamp:.6f} {x:.6f} {y:.6f} {z:.6f} {qx:.6f} {qy:.6f} {qz:.6f} {qw:.6f}\n"
        self.files[topic]['file'].write(line)
        self.files[topic]['file'].flush()
        
        self.pose_counts[topic] += 1
        total = sum(self.pose_counts.values())
        if total % 200 == 0:
            counts_str = ', '.join([f"{t}: {c}" for t, c in self.pose_counts.items()])
            self.get_logger().info(f"已记录: {counts_str}")
    
    def stop_recording(self):
        """停止记录"""
        self.recording = False
        for topic, info in self.files.items():
            f = info['file']
            f.write(f"# End Time: {datetime.now().isoformat()}\n")
            f.write(f"# Total poses: {self.pose_counts[topic]}\n")
            f.close()
            self.get_logger().info(f"{topic}: 保存 {self.pose_counts[topic]} 点 -> {info['path']}")


def main():
    parser = argparse.ArgumentParser(description='ROS 2 轨迹记录器')
    parser.add_argument('--topics', '-t', nargs='+', default=None,
                        help='要订阅的里程计话题列表')
    parser.add_argument('--output', '-o', type=str, default=None,
                        help='输出文件前缀 (默认自动生成)')
    parser.add_argument('--both', action='store_true',
                        help='同时记录 /Odometry 和 /odometry/filtered')
    parser.add_argument('--ekf', action='store_true',
                        help='仅记录 /odometry/filtered')
    parser.add_argument('--no-ekf', action='store_true',
                        help='仅记录 /Odometry')
    
    args = parser.parse_args()
    
    # 确定要订阅的话题
    if args.topics:
        topics = args.topics
    elif args.both:
        topics = ['/Odometry', '/odometry/filtered']
    elif args.ekf:
        topics = ['/odometry/filtered']
    else:
        topics = ['/Odometry']
    
    # 生成输出文件前缀
    if args.output:
        output_prefix = args.output
    else:
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        output_prefix = f"trajectory_{timestamp}"
    
    # 确保输出目录存在
    output_dir = os.path.dirname(output_prefix)
    if output_dir and not os.path.exists(output_dir):
        os.makedirs(output_dir)
    
    rclpy.init()
    node = TrajectoryRecorder(topics, output_prefix)
    
    def signal_handler(sig, frame):
        node.stop_recording()
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(0)
    
    signal.signal(signal.SIGINT, signal_handler)
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_recording()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

