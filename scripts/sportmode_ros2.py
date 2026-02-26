#!/usr/bin/env python3
"""
统一运动控制脚本 - 直接从ROS2 cmd_vel控制机器人
合并了 cmd_vel2lcm_fullspeed.py 和 sportmode_g2fixed.py
"""

import time
import sys
import os
from threading import Thread, Lock

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

from unitree_sdk2py.core.channel import ChannelSubscriber, ChannelFactoryInitialize
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowState_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_ as LowStateHG
from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
from remote_controller import RemoteController, KeyMap
from loguru import logger

STATE_TOPIC = "rt/lowstate"


class SportModeROS2(Node):
    """ROS2直接控制机器人运动的节点"""
    
    def __init__(self):
        super().__init__('sportmode_ros2')
        
        # ==================== 控制参数 ====================
        self.control_frequency = 50.0  # 控制频率 Hz
        self.control_interval = 1.0 / self.control_frequency
        
        # 速度缩放系数
        self.vx_scale = 0.8    # 前进速度缩放
        self.vy_scale = 0.3    # 横向速度缩放
        self.wz_scale = 1.2    # 转向速度缩放
        
        # 死区阈值
        self.linear_deadzone = 0.02   # 线速度死区 (m/s)
        self.angular_deadzone = 0.02  # 角速度死区 (rad/s)
        
        # 命令超时
        self.cmd_timeout = 0.5  # 500ms无新命令则停止
        
        # ==================== 状态变量 ====================
        self.current_twist = Twist()
        self.last_twist_time = 0.0
        self.twist_lock = Lock()
        
        self.running = True
        self.robot_ready = False
        
        # ==================== 初始化机器人 ====================
        self._init_robot()
        
        # ==================== ROS2订阅 ====================
        self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        
        # ==================== 控制线程 ====================
        self.control_thread = Thread(target=self._control_loop, daemon=True)
        self.control_thread.start()
        
        self.get_logger().info("=" * 50)
        self.get_logger().info("🚀 SportMode ROS2 控制节点已启动")
        self.get_logger().info(f"   控制频率: {self.control_frequency} Hz")
        self.get_logger().info(f"   速度缩放: vx×{self.vx_scale}, vy×{self.vy_scale}, ωz×{self.wz_scale}")
        self.get_logger().info(f"   死区阈值: 线速度 {self.linear_deadzone} m/s, 角速度 {self.angular_deadzone} rad/s")
        self.get_logger().info(f"   命令超时: {self.cmd_timeout} s")
        self.get_logger().info("   按遥控器 Select 按钮或 Ctrl+C 退出")
        self.get_logger().info("=" * 50)

    def _init_robot(self):
        """初始化机器人连接"""
        try:
            # 遥控器状态
            self.remote_controller = RemoteController()
            self.low_state = unitree_hg_msg_dds__LowState_()
            
            # 订阅机器人状态
            self.lowstate_subscriber = ChannelSubscriber(STATE_TOPIC, LowStateHG)
            self.lowstate_subscriber.Init(self._low_state_handler, 10)
            
            # 等待机器人连接
            self.get_logger().info("⏳ 等待机器人连接...")
            timeout = 10.0
            start_time = time.time()
            while self.low_state.tick == 0:
                if time.time() - start_time > timeout:
                    raise TimeoutError("机器人连接超时")
                time.sleep(0.02)
            
            # 初始化运动控制客户端
            self.sport_client = LocoClient()
            self.sport_client.SetTimeout(2.0)
            self.sport_client.Init()
            
            self.robot_ready = True
            self.get_logger().info("✅ 机器人连接成功")
            
        except Exception as e:
            self.get_logger().error(f"❌ 机器人初始化失败: {e}")
            self.robot_ready = False

    def _low_state_handler(self, msg: LowStateHG):
        """处理机器人低层状态"""
        self.low_state = msg
        self.remote_controller.set(self.low_state.wireless_remote)
        
        # 检查遥控器退出信号
        if self.remote_controller.button[KeyMap.select] == 1:
            self.get_logger().info("🎮 检测到遥控器 Select 按钮，准备退出...")
            self.running = False

    def cmd_vel_callback(self, msg: Twist):
        """接收ROS2速度命令"""
        with self.twist_lock:
            self.current_twist = msg
            self.last_twist_time = time.time()

    def _apply_deadzone(self, vx, vy, wz):
        """应用死区处理"""
        vx_out = 0.0 if abs(vx) < self.linear_deadzone else vx
        vy_out = 0.0 if abs(vy) < self.linear_deadzone else vy
        wz_out = 0.0 if abs(wz) < self.angular_deadzone else wz
        return vx_out, vy_out, wz_out

    def _control_loop(self):
        """固定频率控制循环"""
        frame_count = 0
        last_stat_time = time.time()
        last_log_time = time.time()
        
        while self.running and rclpy.ok():
            loop_start = time.time()
            frame_count += 1
            
            if not self.robot_ready:
                time.sleep(0.1)
                continue
            
            # 获取当前命令
            with self.twist_lock:
                twist = self.current_twist
                cmd_age = time.time() - self.last_twist_time
            
            # 计算目标速度
            if self.last_twist_time > 0 and cmd_age < self.cmd_timeout:
                # 应用死区
                vx, vy, wz = self._apply_deadzone(
                    twist.linear.x,
                    twist.linear.y,
                    twist.angular.z
                )
                # 应用缩放
                vx *= self.vx_scale
                vy *= self.vy_scale
                wz *= self.wz_scale
            else:
                # 超时或未收到命令，停止
                vx, vy, wz = 0.0, 0.0, 0.0
            
            # 发送控制命令
            try:
                self.sport_client.Move(vx, vy, wz)
            except Exception as e:
                self.get_logger().error(f"控制命令发送失败: {e}")
            
            # 日志（每秒最多1次，且有运动时）
            current_time = time.time()
            if current_time - last_log_time >= 1.0:
                if abs(vx) > 0.001 or abs(vy) > 0.001 or abs(wz) > 0.001:
                    self.get_logger().info(
                        f"🎯 控制: vx={vx:.3f}, vy={vy:.3f}, ωz={wz:.3f}"
                    )
                last_log_time = current_time
            
            # 频率统计（每5秒）
            if current_time - last_stat_time >= 5.0:
                actual_freq = frame_count / (current_time - last_stat_time)
                self.get_logger().info(f"📊 控制频率: {actual_freq:.1f} Hz")
                frame_count = 0
                last_stat_time = current_time
            
            # 精确频率控制
            elapsed = time.time() - loop_start
            sleep_time = self.control_interval - elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)

    def stop(self):
        """安全停止"""
        self.get_logger().info("🛑 正在停止控制器...")
        self.running = False
        
        # 发送停止命令
        if self.robot_ready:
            try:
                for _ in range(5):  # 多次发送确保停止
                    self.sport_client.Move(0, 0, 0)
                    time.sleep(0.02)
                self.get_logger().info("✅ 已发送停止命令")
            except Exception as e:
                self.get_logger().error(f"停止命令发送失败: {e}")

    def destroy_node(self):
        self.stop()
        super().destroy_node()


def main():
    # 配置日志
    logger.remove()
    logger.add(
        sys.stderr, 
        level="INFO",
        format="<green>{time:HH:mm:ss}</green> | <level>{level: <8}</level> | <level>{message}</level>"
    )
    
    # 设置ROS_DOMAIN_ID
    os.environ['ROS_DOMAIN_ID'] = '66'
    
    # 初始化Unitree通信 (使用网口 eno1)
    logger.info("初始化 Unitree SDK 通信...")
    ChannelFactoryInitialize(0, 'eno1')
    
    # 初始化ROS2
    rclpy.init()
    
    node = SportModeROS2()
    
    try:
        while node.running and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        logger.info("收到键盘中断信号")
    except Exception as e:
        logger.error(f"运行异常: {e}")
    finally:
        node.destroy_node()
        rclpy.shutdown()
        logger.info("👋 程序退出")
        os._exit(0)


if __name__ == '__main__':
    main()
