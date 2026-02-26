#!/usr/bin/env python3
"""
语音导航接口 - 根据 yuyin.md 协议实现
直接使用语音命令（forward, backward, goto_toilet等）控制机器人
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseWithCovarianceStamped, Quaternion
from nav_msgs.msg import Odometry
from std_srvs.srv import SetBool
import threading
import time
import math
from typing import Dict, Optional, List, Tuple
import sys
from enum import Enum

# 导入Unitree SDK
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient


class NavigationState(Enum):
    """导航状态"""
    IDLE = "idle"
    RUNNING = "running"
    WAITING = "waiting"
    COMPLETED = "completed"
    GOING_TO_POINT = "going_to_point"


class AutoNavigator:
    """自动导航控制器"""
    def __init__(self, node: Node):
        self.node = node
        self.nav_action_client = ActionClient(node, NavigateToPose, '/navigate_to_pose')
        
        # 导航状态
        self.state = NavigationState.IDLE
        self.current_waypoint_index = 0
        self.waypoints = []
        self.special_points = []
        self.nav_point_messages = []
        self.navigation_thread = None
        self.state_lock = threading.Lock()
        self.nav_future = None
        
        # 点到点导航相关
        self.current_point_nav_handle = None
        self.active_point_nav_thread = None
        self.should_stop_point_nav = False
        
        # 实时位置信息
        self.current_robot_position = None
        self.position_lock = threading.Lock()
        
        # 定义各个目标点位
        self.toilet_point = (6.306083679199219, 16.694746017456055, 90.0)
        self.elevator_point = (4.6106085777282715, -0.5295745730400085, -90.614)
        self.xuting_point = (-1.4344890117645264, -0.07421769201755524, 90.031)  # 序厅
        self.speech_point = (-5.72423791885376, 9.119539260864258, 90.017)
        self.agent_point = (-5.535439968109131, 14.889785766601562, 89.317)
        self.junchen_point = (-1.2519521713256836, 17.7316951751709, -2.200)
        self.security_point = (4.137303352355957, 16.684303283691406, -0.229)
        self.underwater_point = (10.843402862548828, 17.28946304321289, 1.226)
        self.riverside_point = (12.288042068481445, 19.591487884521484, 88.680)
        
        # 30层测试点位
        self.a_floor_point1 = (6.59, 0.06, 1.14)  # 角度

        
        # 1层电梯间 点位缓冲组
        self.b_floor_point0 = (0.1354, 0.292, 180.00)
        self.b_floor_point1 = (0.1331, 0.292, 140.00)
        self.b_floor_point2 = (0.1312, 0.304, 90.00)
        self.b_floor_point3 = (0.1332, 0.296, 40.00)
        self.b_floor_point4 = (0.1354, 0.292, 0.60)
        
        # 保存状态
        self.saved_navigation_state = None
        self.saved_waypoint_index = 0
        self.saved_waypoint_index_before_interrupt = 0
        self.target_point_name = ""
        self.target_point_coords = None  # 当前目标坐标
        self.interrupted_target_point_name = None  # 记录被打断的目标
        self.interrupted_target_point_coords = None  # 记录被打断目标的坐标
        
        # 记录最后到达的特殊点（用于cur_position发布）
        self.last_reached_special_point_name = None
        
        # 当前导航目标点名称（用于cur_position发布"正在前往XXX"）
        self.current_navigating_to_point_name = None
        # 是否正在驻留（已到达特殊点，等待继续指令）
        self.is_staying_at_point = False
        
        # 特殊点名称到索引的映射（用于继续导航）
        self.special_point_name_to_index = {}
        
        # 初始化航点
        self._initialize_waypoints_with_groups()
        
        self.node.get_logger().info("✅ 自动导航控制器初始化完成")
        self.node.get_logger().info(f"🗺️  总航点数: {len(self.waypoints)}")
        self.node.get_logger().info(f"📍 特殊点数: {len(self.special_points)}")
    
    def _initialize_waypoints_with_groups(self):
        """初始化航点列表"""
        self.waypoints = [
            # 第1组：电梯间
            (4.6106085777282715, -0.5295745730400085, -90.614),
            (4.6106085777282715, -0.5295745730400085, -135.387),
            (4.6106085777282715, -0.4637702405452728, 180.411),
            
            # 第2组：序厅
            (-1.4344890117645264, -0.07421769201755524, 90.031),
            
            # 第3组：语音大模型
            (-5.72423791885376, 9.119539260864258, 90.017),
            (-5.72423791885376, 9.119539260864258, 45.017),
            (-5.65846586227417, 9.315577507019043, 0.726),
            (-5.72423791885376, 9.119539260864258, 45.017),
            (-5.855961799621582, 9.249805450439453, 90.902),
            
            # 第4组：智能体
            (-5.535439968109131, 14.889785766601562, 89.317),
            (-5.535439968109131, 14.889785766601562, 45.317),
            (-5.535439968109131, 14.889785766601562, 0.317),
            (-5.535439968109131, 14.889785766601562, 45.317),
            (-5.535439968109131, 14.889785766601562, 89.317),
            
            # 第5组：君臣视频
            (-1.2519521713256836, 17.7316951751709, -2.200),
            (-1.3829209804534912, 17.53520393371582, -45.588),
            (-1.3829208612442017, 17.666810989379883, -89.755),
            
            # 第6组：安全治理平台
            (4.137303352355957, 16.684303283691406, -0.229),
            (4.137303352355957, 16.684303283691406, 89.198),
            
            # 第7组：水下平台
            (10.843402862548828, 17.28946304321289, 1.226),
            (10.778205871582031, 17.15743064880371, 89.420),
            
            # 第8组：江景
            (12.288042068481445, 19.591487884521484, 88.680),
            (12.156189918518066, 19.52401351928711, 2.303),
            (12.15700912475586, 19.39362144470215, -90.067),
        ]
        
        # 特殊点索引
        self.special_points = [0, 3, 4, 9, 14, 17, 19, 21]
        
        # 特殊点对应的nav_point消息
        self.nav_point_messages = [
            "position0",  # 电梯间
            "position1",  # 序厅
            "position2",  # 语音大模型
            "position3",  # 智能体
            "position4",  # 君臣视频
            "position5",  # 安全治理平台
            "position6",  # 水下平台
            "position7"   # 江景
        ]
        
        # 位置名称（用于cur_position）
        self.position_names = [
            "电梯间",
            "序厅",
            "语音大模型展台",
            "智能体体验区",
            "君臣视频",
            "安全治理平台",
            "水下平台",
            "江景平台"
        ]
        
        # 建立特殊点名称到航点索引的映射
        for i, special_idx in enumerate(self.special_points):
            if i < len(self.position_names):
                self.special_point_name_to_index[self.position_names[i]] = special_idx
    
    def euler_to_quaternion(self, yaw_deg):
        """将角度转换为四元数"""
        yaw_rad = yaw_deg * math.pi / 180.0
        cy = math.cos(yaw_rad * 0.5)
        sy = math.sin(yaw_rad * 0.5)
        return 0.0, 0.0, sy, cy
    
    def go_to_specific_point(self, point_name: str, point_coords: Tuple[float, float, float], send_nav_point: bool = False):
        """前往指定点"""
        with self.state_lock:
            # 如果正在执行其他点到点导航，先停止它
            if self.state == NavigationState.GOING_TO_POINT:
                if self.target_point_name != point_name:
                    self.node.get_logger().info(f"🔄 正在去{self.target_point_name}的路上，切换到{point_name}")
                self.should_stop_point_nav = True
                
                # 如果有活动句柄，取消它
                if self.current_point_nav_handle is not None:
                    try:
                        self.current_point_nav_handle.cancel_goal_async()
                    except:
                        pass
                
                # 等待前一个线程退出（为了避免竞争，释放锁后在外部等待可能更好，但这里简化处理）
                # 注意：实际线程退出需要时间，为了简单起见，我们假设停止标志和句柄取消足够
            
            # 如果正在导航循环中，先停止
            if self.state == NavigationState.RUNNING:
                if self.nav_future is not None:
                    try:
                        self.nav_future.cancel()
                    except:
                        pass
            
            # 保存状态用于恢复 (只在非临时状态下保存)
            if self.state in [NavigationState.RUNNING, NavigationState.WAITING, NavigationState.IDLE]:
                self.saved_waypoint_index_before_interrupt = self.current_waypoint_index
                self.saved_waypoint_index = self.current_waypoint_index
                self.saved_navigation_state = self.state
                self.node.get_logger().info(f"💾 保存导航状态: 状态={self.state}, 航点索引={self.current_waypoint_index}")
                
                next_special_index = self._find_next_special_point(self.current_waypoint_index)
                if next_special_index is not None:
                    self.node.get_logger().info(f"🔍 保存的下一个特殊点索引: {next_special_index}")
            elif self.state == NavigationState.COMPLETED:
                self.saved_navigation_state = NavigationState.IDLE
                self.saved_waypoint_index = 0
                self.saved_waypoint_index_before_interrupt = 0
            # 注意：如果是 GOING_TO_POINT，这里的saved_navigation_state保持原值，不覆盖
            
            self.target_point_name = point_name
            self.target_point_coords = point_coords  # 保存当前目标坐标
            self.interrupted_target_point_name = None  # 清除打断记录
            self.interrupted_target_point_coords = None # 清除坐标记录
            self.state = NavigationState.GOING_TO_POINT
            self.should_stop_point_nav = False  # 重置停止标志，这对新线程很重要
            self.is_staying_at_point = False
            self.current_navigating_to_point_name = point_name  # 设置当前导航目标
        
        def navigate_to_point():
            thread_name = threading.current_thread().name
            self.node.get_logger().info(f"🚀 启动点到点导航线程: {thread_name}, 目标: {point_name}")
            
            # 等待一小段时间，确保前一个线程看到停止标志
            time.sleep(0.5)
            
            # 再次检查停止标志（可能刚启动就被取消）
            if self.should_stop_point_nav and self.target_point_name != point_name:
                self.node.get_logger().info(f"⏹️ {point_name}在启动时被取消（目标已变更）")
                return
            
            success = self._navigate_to_waypoint_direct(point_name, point_coords, send_nav_point)
            
            # 检查是否被停止
            if self.should_stop_point_nav:
                self.node.get_logger().info(f"⏹️ {point_name}导航被中断")
                with self.state_lock:
                    self.current_navigating_to_point_name = None
                return
            
            with self.state_lock:
                if success:
                    self.node.get_logger().info(f"✅ 已到达{point_name}")
                    # 更新最后到达的特殊点名称
                    self.last_reached_special_point_name = point_name
                    self.node.get_logger().info(f"📌 更新最后到达点: {point_name}")
                    
                    # 发送nav_point消息
                    if send_nav_point and hasattr(self.node, 'on_special_point_reached'):
                        # 查找对应的position索引
                        if point_name in self.position_names:
                            pos_idx = self.position_names.index(point_name)
                            if pos_idx < len(self.nav_point_messages):
                                self.node.on_special_point_reached(self.nav_point_messages[pos_idx])
                    
                    # 更新航点索引到该点对应的位置（如果是特殊点的话）
                    if point_name in self.special_point_name_to_index:
                        self.current_waypoint_index = self.special_point_name_to_index[point_name]
                        self.node.get_logger().info(f"📍 更新航点索引到: {self.current_waypoint_index}")
                    
                    self.state = NavigationState.WAITING  # 到达后进入等待状态
                    self.is_staying_at_point = True
                    self.current_navigating_to_point_name = None
                    self.target_point_name = ""
                else:
                    self.node.get_logger().warning(f"⚠️ 前往{point_name}失败")
                    self.state = NavigationState.IDLE
                    self.current_navigating_to_point_name = None
                    self.target_point_name = ""
            
            self.node.get_logger().info(f"🏁 点到点导航线程结束: {thread_name}, 目标: {point_name}")
        
        self.active_point_nav_thread = threading.Thread(
            target=navigate_to_point, 
            name=f"point_nav_{point_name}_{int(time.time())}"
        )
        self.active_point_nav_thread.daemon = True
        self.active_point_nav_thread.start()
        
        self.node.get_logger().info(f"🗺️ 开始导航到{point_name}")
        return True

    def go_to_b_floor_point4_via_buffer(self):
        """前往 1 楼层 point4：按缓冲点 point0 -> point1 -> point2 -> point3 -> point4 依次导航"""
        buffer_points = [
            ("电梯间缓冲点0", self.b_floor_point0),
            ("电梯间缓冲点1", self.b_floor_point1),
            ("电梯间缓冲点2", self.b_floor_point2),
            ("电梯间缓冲点3", self.b_floor_point3),
            ("电梯间测试点4", self.b_floor_point4),
        ]

        with self.state_lock:
            # 如果正在执行其他点到点导航，先停止它
            if self.state == NavigationState.GOING_TO_POINT:
                self.should_stop_point_nav = True
                if self.current_point_nav_handle is not None:
                    try:
                        self.current_point_nav_handle.cancel_goal_async()
                    except:
                        pass

            # 如果正在导航循环中，先停止
            if self.state == NavigationState.RUNNING:
                if self.nav_future is not None:
                    try:
                        self.nav_future.cancel()
                    except:
                        pass

            # 保存状态用于恢复
            if self.state in [NavigationState.RUNNING, NavigationState.WAITING, NavigationState.IDLE]:
                self.saved_waypoint_index_before_interrupt = self.current_waypoint_index
                self.saved_waypoint_index = self.current_waypoint_index
                self.saved_navigation_state = self.state
            elif self.state == NavigationState.COMPLETED:
                self.saved_navigation_state = NavigationState.IDLE
                self.saved_waypoint_index = 0
                self.saved_waypoint_index_before_interrupt = 0

            self.target_point_name = "电梯间目标点"
            self.target_point_coords = self.b_floor_point4
            self.interrupted_target_point_name = None
            self.interrupted_target_point_coords = None
            self.state = NavigationState.GOING_TO_POINT
            self.should_stop_point_nav = False
            self.is_staying_at_point = False
            self.current_navigating_to_point_name = "电梯间目标点"

        def navigate_buffer_points():
            thread_name = threading.current_thread().name
            self.node.get_logger().info(f"🚀 启动电梯间缓冲导航线程: {thread_name}")
            time.sleep(0.5)

            for point_name, point_coords in buffer_points:
                if self.should_stop_point_nav:
                    self.node.get_logger().info(f"⏹️ 1楼层缓冲导航被中断，停止于: {point_name}")
                    with self.state_lock:
                        self.current_navigating_to_point_name = None
                    return

                self.node.get_logger().info(f"🧭 前往缓冲点: {point_name}")
                success = self._navigate_to_waypoint_direct(point_name, point_coords, False)
                if not success:
                    self.node.get_logger().warning(f"⚠️ 前往{point_name}失败，终止B楼层缓冲导航")
                    with self.state_lock:
                        self.state = NavigationState.IDLE
                        self.current_navigating_to_point_name = None
                        self.target_point_name = ""
                    return

                time.sleep(0.2)

            with self.state_lock:
                self.node.get_logger().info("✅ 已到达电梯间目标点（缓冲路径完成）")
                self.last_reached_special_point_name = "电梯间目标点"
                self.state = NavigationState.WAITING
                self.is_staying_at_point = True
                self.current_navigating_to_point_name = None
                self.target_point_name = ""

            self.node.get_logger().info(f"🏁 1楼层缓冲导航线程结束: {thread_name}")

        self.active_point_nav_thread = threading.Thread(
            target=navigate_buffer_points,
            name=f"b_floor_buffer_nav_{int(time.time())}"
        )
        self.active_point_nav_thread.daemon = True
        self.active_point_nav_thread.start()

        self.node.get_logger().info("🗺️ 开始1楼层缓冲导航(point0->point1->point2->point3->point4)")
        return True
    
    def _stop_current_point_navigation(self):
        """停止当前的点到点导航"""
        with self.state_lock:
            self.should_stop_point_nav = True
            if self.current_point_nav_handle is not None:
                try:
                    self.current_point_nav_handle.cancel_goal_async()
                    self.node.get_logger().info("⏹️ 已取消当前点到点导航")
                except:
                    pass
    
    def _find_next_special_point(self, current_index: int) -> Optional[int]:
        """找到当前索引之后的下一个特殊点索引"""
        for special_index in self.special_points:
            if special_index > current_index:
                return special_index
        return None
    
    def _find_previous_special_point(self, current_index: int) -> Optional[int]:
        """找到当前索引之前的最后一个特殊点索引"""
        prev_special = None
        for special_index in self.special_points:
            if special_index < current_index:
                prev_special = special_index
            else:
                break
        return prev_special
    
    def start_or_resume_navigation(self):
        """开始或继续导航
        
        继续导航逻辑：
        - 如果在特殊点等待（WAITING状态），则从当前特殊点继续导航到下一个特殊点
        - 如果是空闲状态（IDLE），根据当前航点索引继续导航
        """
        with self.state_lock:
            if self.state == NavigationState.RUNNING:
                self.node.get_logger().info("⚠️ 导航正在进行中，忽略继续命令")
                return False
            
            if self.state == NavigationState.GOING_TO_POINT:
                self.node.get_logger().info(f"⚠️ 正在去{self.target_point_name}的路上，忽略继续命令")
                return False
            
            # 1. 优先恢复被中断的特定点导航
            if self.interrupted_target_point_name and self.interrupted_target_point_coords:
                target_name = self.interrupted_target_point_name
                target_coords = self.interrupted_target_point_coords
                self.node.get_logger().info(f"🔄 恢复被中断的导航目标: {target_name}")
                
                # 清除中断记录（在调用go_to_specific_point之前）
                self.interrupted_target_point_name = None
                self.interrupted_target_point_coords = None
        
        # 释放锁后调用go_to_specific_point（它会重新获取锁）
        if target_name and target_coords:
            self.go_to_specific_point(target_name, target_coords, True)
            return True
        
        with self.state_lock:
            if self.state == NavigationState.COMPLETED:
                self.node.get_logger().info("✅ 所有航点已完成，重新开始导航")
                self.current_waypoint_index = 0
                self.state = NavigationState.IDLE
            
            if self.state == NavigationState.WAITING:
                # 从当前特殊点继续导航到下一个特殊点
                self.is_staying_at_point = False
                self.should_stop_point_nav = False  # 重置停止标志
                
                # 找到下一个特殊点
                next_special_idx = self._find_next_special_point(self.current_waypoint_index)
                if next_special_idx is not None:
                    # 设置导航目标名称
                    special_pos_idx = self.special_points.index(next_special_idx)
                    if special_pos_idx < len(self.position_names):
                        self.current_navigating_to_point_name = self.position_names[special_pos_idx]
                        self.node.get_logger().info(f"📍 下一目标: {self.current_navigating_to_point_name}")
                
                self.state = NavigationState.RUNNING
                self.node.get_logger().info("▶️ 从特殊点等待状态继续导航")
                return True
            
            if self.state == NavigationState.IDLE:
                if self.current_waypoint_index >= len(self.waypoints):
                    self.current_waypoint_index = 0
                
                self.should_stop_point_nav = False  # 重置停止标志
                
                # 设置导航目标名称
                next_special_idx = self._find_next_special_point(self.current_waypoint_index)
                if next_special_idx is None:
                    # 如果当前位置就是特殊点
                    if self.current_waypoint_index in self.special_points:
                        next_special_idx = self._find_next_special_point(self.current_waypoint_index)
                
                if next_special_idx is not None:
                    special_pos_idx = self.special_points.index(next_special_idx)
                    if special_pos_idx < len(self.position_names):
                        self.current_navigating_to_point_name = self.position_names[special_pos_idx]
                elif self.current_waypoint_index == 0:
                    # 从头开始，目标是第一个特殊点
                    if len(self.position_names) > 0:
                        self.current_navigating_to_point_name = self.position_names[0]
                
                self.is_staying_at_point = False
                self.state = NavigationState.RUNNING
                self.node.get_logger().info("🚀 开始新的导航")
                
                self.navigation_thread = threading.Thread(target=self._navigation_loop)
                self.navigation_thread.daemon = True
                self.navigation_thread.start()
                return True
        
        return False
    
    def stop_navigation(self):
        """停止导航"""
        self.node.get_logger().info("🛑 开始停止导航...")

        with self.state_lock:
            # 如果正在前往特定点，保存该点以便continue恢复
            if self.state == NavigationState.GOING_TO_POINT and self.target_point_name:
                self.interrupted_target_point_name = self.target_point_name
                self.interrupted_target_point_coords = self.target_point_coords
                self.node.get_logger().info(f"💾 保存被中断的导航目标: {self.interrupted_target_point_name}")

        # 先设置停止标志（不加锁，避免死锁）
        self.should_stop_point_nav = True
        
        with self.state_lock:
            current_state = self.state
            self.node.get_logger().info(f"🛑 当前状态: {current_state}")
            
            # 如果正在导航循环中
            if current_state == NavigationState.RUNNING:
                if self.nav_future is not None:
                    try:
                        self.nav_future.cancel()
                        self.node.get_logger().info("🛑 已取消导航循环")
                    except:
                        pass
            
            # 如果正在点到点导航
            if current_state == NavigationState.GOING_TO_POINT:
                if self.current_point_nav_handle is not None:
                    try:
                        self.current_point_nav_handle.cancel_goal_async()
                        self.node.get_logger().info("🛑 已取消点到点导航")
                    except:
                        pass
            
            self.saved_navigation_state = None
            self.target_point_name = ""
            self.current_navigating_to_point_name = None
            self.is_staying_at_point = False
            self.state = NavigationState.IDLE
        
        self.node.get_logger().info("🛑 导航已停止")
    
    def _navigation_loop(self):
        """导航主循环"""
        self.node.get_logger().info("⏳ 等待3秒让定位稳定...")
        time.sleep(3)
        
        while self.current_waypoint_index < len(self.waypoints):
            with self.state_lock:
                if self.state != NavigationState.RUNNING:
                    break
            
            goal_x, goal_y, goal_yaw_deg = self.waypoints[self.current_waypoint_index]
            is_special = (self.current_waypoint_index in self.special_points)
            
            # 更新当前导航目标名称
            if is_special:
                special_pos_idx = self.special_points.index(self.current_waypoint_index)
                if special_pos_idx < len(self.position_names):
                    with self.state_lock:
                        self.current_navigating_to_point_name = self.position_names[special_pos_idx]
            
            success = self._navigate_to_waypoint_simple(
                self.current_waypoint_index,
                goal_x, goal_y, goal_yaw_deg,
                is_special
            )
            
            if not success:
                self.node.get_logger().error(f"❌ 导航到航点 {self.current_waypoint_index + 1} 失败")
                with self.state_lock:
                    self.state = NavigationState.IDLE
                    self.current_navigating_to_point_name = None
                break
            
            self.current_waypoint_index += 1
            
            if (self.current_waypoint_index - 1) in self.special_points:
                special_index = self.special_points.index(self.current_waypoint_index - 1)
                if special_index < len(self.nav_point_messages):
                    position_name = self.nav_point_messages[special_index]
                    self.node.get_logger().info(f"📍 到达特殊点，发送nav_point: {position_name}")
                    
                    # 更新最后到达的特殊点名称（用于cur_position发布）
                    if special_index < len(self.position_names):
                        with self.state_lock:
                            self.last_reached_special_point_name = self.position_names[special_index]
                            self.current_navigating_to_point_name = None
                            self.is_staying_at_point = True
                        self.node.get_logger().info(f"📌 更新最后到达点: {self.last_reached_special_point_name}")
                    
                    if hasattr(self.node, 'on_special_point_reached'):
                        self.node.on_special_point_reached(position_name)
                
                if self.current_waypoint_index < len(self.waypoints):
                    with self.state_lock:
                        self.state = NavigationState.WAITING
                        self.is_staying_at_point = True
                    self.node.get_logger().info("⏸️ 到达特殊点，等待继续命令...")
                    
                    while True:
                        with self.state_lock:
                            if self.state != NavigationState.WAITING:
                                # 继续导航时，设置下一个目标
                                if self.state == NavigationState.RUNNING:
                                    next_special_idx = self._find_next_special_point(self.current_waypoint_index)
                                    if next_special_idx is not None:
                                        sp_idx = self.special_points.index(next_special_idx)
                                        if sp_idx < len(self.position_names):
                                            self.current_navigating_to_point_name = self.position_names[sp_idx]
                                    self.is_staying_at_point = False
                                break
                        time.sleep(0.1)
                else:
                    time.sleep(0.5)
            else:
                time.sleep(0.5)
        
        if self.current_waypoint_index >= len(self.waypoints):
            with self.state_lock:
                self.state = NavigationState.COMPLETED
                self.current_navigating_to_point_name = None
                self.is_staying_at_point = False
            self.node.get_logger().info("✅ 所有航点导航完成！")
    
    def _navigate_to_waypoint_simple(self, index: int, goal_x: float, goal_y: float, 
                                    goal_yaw_deg: float, send_nav_point: bool = False) -> bool:
        """导航到指定航点"""
        return self._navigate_to_waypoint_direct(
            f"航点 {index + 1}", 
            (goal_x, goal_y, goal_yaw_deg), 
            send_nav_point
        )
    
    def _navigate_to_waypoint_direct(self, point_name: str, point_coords: Tuple[float, float, float], 
                                    send_nav_point: bool = False) -> bool:
        """直接导航到指定点"""
        goal_x, goal_y, goal_yaw_deg = point_coords
        
        self.node.get_logger().info(f"⏳ 等待导航服务器，目标点: {point_name}...")
        try:
            if not self.nav_action_client.wait_for_server(timeout_sec=10.0):
                self.node.get_logger().error(f"❌ 导航服务器未响应，目标点: {point_name}")
                return False
        except Exception as e:
            self.node.get_logger().error(f"❌ 导航服务器等待出错: {e}")
            return False
        
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.pose.position.x = goal_x
        goal_msg.pose.pose.position.y = goal_y
        goal_msg.pose.pose.position.z = 0.0
        
        qx, qy, qz, qw = self.euler_to_quaternion(goal_yaw_deg)
        goal_msg.pose.pose.orientation.x = qx
        goal_msg.pose.pose.orientation.y = qy
        goal_msg.pose.pose.orientation.z = qz
        goal_msg.pose.pose.orientation.w = qw
        
        self.node.get_logger().info(f"🗺️ 发送导航目标到{point_name}: ({goal_x:.3f}, {goal_y:.3f}), {goal_yaw_deg:.1f}°")
        
        try:
            future = self.nav_action_client.send_goal_async(goal_msg)
            
            start_time = time.time()
            # 标记是否需要取消
            need_to_cancel = False
            
            while not future.done():
                time.sleep(0.1)
                if time.time() - start_time > 5.0:
                    self.node.get_logger().warning(f"⚠️ 发送目标到{point_name}超时")
                    # 超时通常意味着没发出去或者通信断了，可以放弃
                    return False
                
                # 检查是否需要停止
                if self.should_stop_point_nav:
                    self.node.get_logger().info(f"⏹️ {point_name}导航请求期间被停止，将等待句柄并取消")
                    need_to_cancel = True
                    # 即使停止，也要等待 future 完成以便取消它，不应该直接 return
            
            goal_handle = future.result()
            
            if not goal_handle.accepted:
                self.node.get_logger().error(f"❌ {point_name}目标被拒绝")
                return False
            
            # 保存句柄
            with self.state_lock:
                self.current_point_nav_handle = goal_handle
                
            # 如果在等待期间被要求停止，立即取消
            if need_to_cancel or self.should_stop_point_nav:
                self.node.get_logger().info(f"⏹️ {point_name}导航立即取消")
                try:
                    goal_handle.cancel_goal_async()
                except:
                    pass
                return False
            
            get_result_future = goal_handle.get_result_async()
            
            while not get_result_future.done():
                time.sleep(0.3)  # 更短的检查间隔
                
                # 检查是否需要停止（不持有锁太久）
                if self.should_stop_point_nav:
                    self.node.get_logger().info(f"⏹️ {point_name}导航被请求停止(执行阶段)")
                    try:
                        goal_handle.cancel_goal_async()
                    except:
                        pass
                    return False
            
            result = get_result_future.result().result
            
            with self.state_lock:
                self.current_point_nav_handle = None
            
            if result:
                self.node.get_logger().info(f"✅ 成功到达{point_name}")
                return True
            else:
                self.node.get_logger().error(f"❌ {point_name}导航失败")
                return False
                
        except Exception as e:
            self.node.get_logger().error(f"❌ {point_name}导航错误: {e}")
            return False
    
    def get_current_position_name(self) -> str:
        """获取当前位置名称
        
        返回规则：
        1. 如果正在导航途中（RUNNING或GOING_TO_POINT状态）：返回"正在前往XXX"
        2. 如果在特殊点驻留（WAITING状态或is_staying_at_point为True）：返回当前特殊点名称
        3. 如果是空闲状态（IDLE）：返回最后到达的特殊点名称
        """
        with self.state_lock:
            # 情况1：正在导航途中
            if self.state in [NavigationState.RUNNING, NavigationState.GOING_TO_POINT]:
                if self.current_navigating_to_point_name:
                    return f"正在前往{self.current_navigating_to_point_name}"
                elif self.target_point_name:
                    return f"正在前往{self.target_point_name}"
            
            # 情况2：在特殊点驻留
            if self.state == NavigationState.WAITING or self.is_staying_at_point:
                if self.last_reached_special_point_name:
                    return self.last_reached_special_point_name
                # 查找当前特殊点名称
                if self.current_waypoint_index > 0:
                    prev_index = self.current_waypoint_index - 1
                    if prev_index in self.special_points:
                        special_idx = self.special_points.index(prev_index)
                        if special_idx < len(self.position_names):
                            return self.position_names[special_idx]
            
            # 情况3：空闲状态或其他情况，返回最后到达的特殊点
            if self.last_reached_special_point_name:
                return self.last_reached_special_point_name
            
            # 情况4：没有到达过任何特殊点，返回第一个位置
            if self.position_names:
                return self.position_names[0]
            
            return "未知位置"
    
    def get_current_progress(self) -> Tuple[int, int]:
        """获取当前进度"""
        return self.current_waypoint_index, len(self.waypoints)
    
    def is_running(self) -> bool:
        """检查是否正在运行"""
        with self.state_lock:
            return self.state == NavigationState.RUNNING
    
    def is_going_to_point(self) -> bool:
        """检查是否正在去指定点"""
        with self.state_lock:
            return self.state == NavigationState.GOING_TO_POINT


class RobotMotionController:
    """机器人运动控制器"""
    def __init__(self, node: Node):
        self.node = node
        self.running = True
        self.current_cmd = [0.0, 0.0, 0.0]
        
        # 速度参数配置
        self.linear_speed = 0.3
        self.strafe_speed = 0.2
        self.rotate_speed = 0.4
        
        # 运动持续时间配置
        self.move_duration = 5.0
        self.turn_duration = 5.0
        
        # 初始化机器人控制
        try:
            self.sport_client = LocoClient()
            self.sport_client.SetTimeout(2.0)
            self.sport_client.Init()
            self.node.get_logger().info("✅ G1运动控制器初始化完成")
        except Exception as e:
            self.node.get_logger().error(f"❌ G1运动控制器初始化失败: {e}")
            self.sport_client = None
    
    def _send_move_command(self, vx=0.0, vy=0.0, ωz=0.0, action_name=""):
        """发送移动命令"""
        try:
            if self.sport_client is not None:
                self.sport_client.Move(vx, vy, ωz)
                if action_name:
                    self.node.get_logger().info(f'🚗 {action_name}: vx={vx:.3f}, vy={vy:.3f}, ωz={ωz:.3f}')
            else:
                if action_name:
                    self.node.get_logger().info(f'🚗 [模拟] {action_name}: vx={vx:.3f}, vy={vy:.3f}, ωz={ωz:.3f}')
        except Exception as e:
            self.node.get_logger().error(f"❌ 运动命令发送失败: {e}")
    
    def _send_move_command_for_duration(self, vx=0.0, vy=0.0, ωz=0.0, duration=5.0, action_name=""):
        """发送移动命令并持续一段时间"""
        try:
            start_time = time.time()
            
            if action_name:
                self.node.get_logger().info(f'⏱️ 开始{action_name}，持续时间: {duration}秒')
            
            while time.time() - start_time < duration:
                self._send_move_command(vx, vy, ωz, action_name)
                time.sleep(0.1)
            
            self._send_move_command(vx=0.0, vy=0.0, ωz=0.0, action_name=f"{action_name}结束")
            
            if action_name:
                self.node.get_logger().info(f'✅ {action_name}完成，持续{duration:.1f}秒')
                
        except Exception as e:
            self.node.get_logger().error(f"❌ {action_name}命令执行失败: {e}")


class AudioNavigationInterface(Node):
    """语音导航接口 - 根据 yuyin.md 协议实现"""
    
    def __init__(self):
        super().__init__('audio_navigation_interface')
        
        # 发布器
        self.nav_pub = self.create_publisher(String, '/agent/nav_point', 10)
        self.cur_position_pub = self.create_publisher(String, '/agent/cur_position', 10)
        
        # 订阅器
        self.sub_pubcmd = self.create_subscription(
            String,
            '/agent/pubcmd',
            self.pubcmd_callback,
            10
        )
        
        # 订阅机器人位置
        self.sub_odom = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )
        
        # 初始化控制器
        self.navigator = AutoNavigator(self)
        self.motion_controller = RobotMotionController(self)
        
        # 电梯模式服务客户端
        self.elevator_mode_client = self.create_client(SetBool, '/livo2/set_elevator_mode')
        
        # 切图触发发布器（String 类型，匹配 map_switch 节点）
        self.map_switch_pub = self.create_publisher(String, '/agent/switch', 10)
        
        # LIVO2 重置位姿发布器
        self.reset_pose_pub_ = self.create_publisher(
            PoseWithCovarianceStamped, '/livo2/reset_pose', 10)
        self.initial_pose_pub_ = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10) # 同步更新 ICP
        
        # A 楼层初始位姿配置（从 map_switch.yaml 复制）
        self.floor_a_init_pose = (4.54, -3.59, 1.59)  # x, y, yaw (弧度)
        
        # 位置发布线程
        self.position_publish_thread = None
        self.position_publish_running = True
        self.position_publish_running = True
        self._start_position_publisher()
        
        # ICP 状态订阅
        self.icp_ready = False
        self.icp_ready_sub = self.create_subscription(
            Bool, '/icp/ready', self._icp_ready_callback, 
            10)

        # 引导流程状态：首次 start_guiding 先执行电梯缓冲组与切图
        self.bootstrap_sequence_started = False
        self.bootstrap_sequence_completed = False
            
        self.get_logger().info("✅ 语音导航接口启动成功")
        self.get_logger().info("📡 订阅话题: /agent/pubcmd")
        self.get_logger().info("📡 发布话题: /agent/nav_point, /agent/cur_position")
        self.get_logger().info("🗺️ 支持的命令:")
        self.get_logger().info("  运动控制: stop, forward, backward, left, right, turnleft, turnright")
        self.get_logger().info("  导航目标: goto_toilet, goto_elevator, goto_xuting, goto_speech_station, goto_agent_station")
        self.get_logger().info("            goto_junchen_station, goto_security_station, goto_underwater_station, goto_riverside_station")
        self.get_logger().info("  导航控制: start_guiding, continue_guiding")
        self.get_logger().info("  查询位置: where")

    def _mark_bootstrap_ready_for_main_route(self):
        """首次缓冲组+切图完成后，将主导航起点设置为 position1 对应航点（索引3）"""
        with self.navigator.state_lock:
            # position1(序厅) 对应特殊点索引 3
            self.navigator.current_waypoint_index = 3
            self.navigator.state = NavigationState.WAITING
            self.navigator.is_staying_at_point = True
            self.navigator.current_navigating_to_point_name = None
            self.navigator.target_point_name = ""

        self.bootstrap_sequence_completed = True
        self.bootstrap_sequence_started = False
        self.get_logger().info("✅ 首次引导流程完成：continue_guiding 将从 position1(序厅) 开始")
    
    def odom_callback(self, msg: Odometry):
        """接收里程计/ICP定位结果"""
        try:
            robot_x = msg.pose.pose.position.x
            robot_y = msg.pose.pose.position.y
            
            with self.navigator.position_lock:
                self.navigator.current_robot_position = (robot_x, robot_y)
        except Exception as e:
            self.get_logger().debug(f"处理位置信息出错: {e}")
    
    def _icp_ready_callback(self, msg):
        """处理 ICP 就绪状态"""
        self.icp_ready = msg.data
        if self.icp_ready:
            self.get_logger().info("📡 ICP 已就绪")
        else:
            self.get_logger().info("📡 ICP 正在重新初始化...")

    def on_special_point_reached(self, position_name: str):
        """到达特殊点的回调"""
        self.send_nav_point(position_name)
    
    def pubcmd_callback(self, msg):
        """处理 /agent/pubcmd 消息"""
        command = msg.data.strip().lower()
        self.get_logger().info(f"📨 收到语音命令: {command}")
        
        # 运动控制命令
        if command == "stop":
            self.get_logger().info("🛑 执行停止命令")
            self.motion_controller._send_move_command(vx=0.0, vy=0.0, ωz=0.0, action_name="停止")
            # 同时停止导航
            self.navigator.stop_navigation()
            
        elif command == "forward":
            self.get_logger().info("⬆️ 执行前进命令")
            self.motion_controller._send_move_command_for_duration(
                vx=self.motion_controller.linear_speed,
                duration=self.motion_controller.move_duration,
                action_name="前进"
            )
            
        elif command == "backward":
            self.get_logger().info("⬇️ 执行后退命令")
            self.motion_controller._send_move_command_for_duration(
                vx=-self.motion_controller.linear_speed,
                duration=self.motion_controller.move_duration,
                action_name="后退"
            )
            
        elif command == "left":
            self.get_logger().info("⬅️ 执行左移命令")
            self.motion_controller._send_move_command_for_duration(
                vy=self.motion_controller.strafe_speed,
                duration=self.motion_controller.move_duration,
                action_name="左移"
            )
            
        elif command == "right":
            self.get_logger().info("➡️ 执行右移命令")
            self.motion_controller._send_move_command_for_duration(
                vy=-self.motion_controller.strafe_speed,
                duration=self.motion_controller.move_duration,
                action_name="右移"
            )
            
        elif command == "turnleft":
            self.get_logger().info("↪️ 执行左转命令")
            self.motion_controller._send_move_command_for_duration(
                ωz=self.motion_controller.rotate_speed,
                duration=self.motion_controller.turn_duration,
                action_name="左转"
            )
            
        elif command == "turnright":
            self.get_logger().info("↩️ 执行右转命令")
            self.motion_controller._send_move_command_for_duration(
                ωz=-self.motion_controller.rotate_speed,
                duration=self.motion_controller.turn_duration,
                action_name="右转"
            )
        
        # 导航目标命令
        elif command == "goto_toilet":
            self.get_logger().info("🚽 前往厕所")
            self.navigator.go_to_specific_point("厕所", self.navigator.toilet_point, False)
            
        elif command == "goto_elevator":
            self.get_logger().info("🛗 前往电梯间")
            self.navigator.go_to_specific_point("电梯间", self.navigator.elevator_point, True)
            
        elif command == "goto_xuting":
            self.get_logger().info("🏛️ 前往序厅")
            self.navigator.go_to_specific_point("序厅", self.navigator.xuting_point, True)
            
        elif command == "goto_speech_station":
            self.get_logger().info("🎤 前往语音大模型展台")
            self.navigator.go_to_specific_point("语音大模型展台", self.navigator.speech_point, True)
            
        elif command == "goto_agent_station":
            self.get_logger().info("🤖 前往智能体体验区")
            self.navigator.go_to_specific_point("智能体体验区", self.navigator.agent_point, True)
            
        elif command == "goto_junchen_station":
            self.get_logger().info("🎬 前往君臣视频")
            self.navigator.go_to_specific_point("君臣视频", self.navigator.junchen_point, True)
            
        elif command == "goto_security_station":
            self.get_logger().info("🛡️ 前往安全治理平台")
            self.navigator.go_to_specific_point("安全治理平台", self.navigator.security_point, True)
            
        elif command == "goto_underwater_station":
            self.get_logger().info("🌊 前往水下平台")
            self.navigator.go_to_specific_point("水下平台", self.navigator.underwater_point, True)
            
        elif command == "goto_riverside_station":
            self.get_logger().info("🏞️ 前往江景平台")
            self.navigator.go_to_specific_point("江景平台", self.navigator.riverside_point, True)
        
        # B楼层测试点命令
        elif command == "goto_b_floor_point4":
            # 经由缓冲点依次到达 point4，避免一次性180度原地旋转导致卡顿
            self.get_logger().info("前往电梯间 (1楼层目标点4，按缓冲点依次导航)")
            self.navigator.go_to_b_floor_point4_via_buffer()
            # 在到达后触发电梯模式和切图，使用线程监控
            threading.Thread(target=self._on_elevator_point_reached, daemon=True).start()
            
        elif command == "goto_a_floor_point1":
            # 到达新楼层后，先禁用电梯模式让 LIVO2 恢复，再重置位姿
            self.get_logger().info("🛗 收到前往30楼层测试点1指令")
            threading.Thread(target=self._goto_a_floor_1_thread, daemon=True).start()
            
        elif command == "test_switch":
            self.get_logger().info("🧪 收到切图测试指令")
            threading.Thread(target=self._test_switch_thread, daemon=True).start()


        
        # 导航控制命令
        elif command in ["start_guiding", "continue_guiding"]:
            self.get_logger().info("▶️ 开始/继续导航")

            # 首次 start：先去电梯间缓冲组 point0->point4，并在到达后自动切图
            if command == "start_guiding" and not self.bootstrap_sequence_completed:
                if self.bootstrap_sequence_started:
                    self.get_logger().info("⏳ 首次引导流程进行中，请等待到达point4并完成切图")
                    return

                if self.navigator.is_running() or self.navigator.is_going_to_point():
                    self.get_logger().info("⚠️ 当前有导航任务在执行，忽略首次引导启动")
                    return

                self.bootstrap_sequence_started = True
                self.get_logger().info("🚀 首次引导：执行电梯间缓冲组导航(point0->point4)")
                self.navigator.go_to_b_floor_point4_via_buffer()
                threading.Thread(target=self._on_elevator_point_reached, daemon=True).start()
                return

            # 在首次流程未完成前，continue 不进入主路线
            if command == "continue_guiding" and not self.bootstrap_sequence_completed:
                if self.bootstrap_sequence_started:
                    self.get_logger().info("⏳ 首次引导流程未完成，请等待 point4 切图结束后再 continue_guiding")
                else:
                    self.get_logger().info("ℹ️ 请先发送 start_guiding 执行首次引导流程")
                return
            
            if self.navigator.is_running():
                self.get_logger().info("⚠️ 导航正在进行中")
                return
            
            if self.navigator.is_going_to_point():
                self.get_logger().info("⚠️ 正在前往指定点")
                return
            
            success = self.navigator.start_or_resume_navigation()
            if success:
                current, total = self.navigator.get_current_progress()
                self.get_logger().info(f"🗺️ 导航进度: {current + 1}/{total}")
        
        # 查询位置命令
        elif command == "where":
            position_name = self.navigator.get_current_position_name()
            self.get_logger().info(f"📍 当前位置: {position_name}")
            self.send_cur_position(position_name)
        
        else:
            self.get_logger().warning(f"❓ 未知命令: {command}")
    
    def send_nav_point(self, position_name: str):
        """发送导航点消息"""
        msg = String()
        msg.data = position_name
        self.nav_pub.publish(msg)
        self.get_logger().info(f"📍 发送nav_point: {position_name} 到话题 /agent/nav_point")
    
    def send_cur_position(self, position_name: str):
        """发送当前位置消息"""
        if not position_name or position_name == "未知位置":
            return
        
        msg = String()
        msg.data = position_name
        self.cur_position_pub.publish(msg)
        self.get_logger().info(f"📍 发送cur_position: {position_name}")
    
    def _set_elevator_mode(self, enable: bool):
        """设置电梯模式（启用/禁用 LIVO2 的 TF 发布）"""
        if not self.elevator_mode_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warning("⚠️ 电梯模式服务不可用")
            return False
        
        req = SetBool.Request()
        req.data = enable
        future = self.elevator_mode_client.call_async(req)
        
        # 使用 spin_once 等待服务响应（避免在回调中阻塞死锁）
        timeout = 3.0
        start = time.time()
        while not future.done() and (time.time() - start) < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
        
        if future.done():
            try:
                result = future.result()
                if result and result.success:
                    mode_str = "启用" if enable else "禁用"
                    self.get_logger().info(f"🛗 电梯模式已{mode_str}: {result.message}")
                    return True
                else:
                    self.get_logger().warning(f"⚠️ 电梯模式设置失败")
                    return False
            except Exception as e:
                self.get_logger().warning(f"⚠️ 电梯模式服务响应异常: {e}")
                return False
        else:
            self.get_logger().warning("⚠️ 电梯模式服务调用超时")
            return False
    
    def _reset_livo2_pose(self, x=None, y=None, yaw=None):
        """重置 LIVO2 状态"""
        # 如果未指定，使用默认值 (A 楼层初始位姿)
        if x is None or y is None or yaw is None:
            x, y, yaw = self.floor_a_init_pose
            
        yaw_deg = math.degrees(yaw)
        
        # 等待订阅者连接
        max_wait = 3.0
        wait_start = time.time()
        sub_count_livo2 = self.reset_pose_pub_.get_subscription_count()
        sub_count_initial = self.initial_pose_pub_.get_subscription_count()
        self.get_logger().info(f"🔍 LIVO2 重置位姿话题订阅者数量: {sub_count_livo2}, initialpose订阅者数量: {sub_count_initial}")
        
        while (sub_count_livo2 == 0 or sub_count_initial == 0) and (time.time() - wait_start) < max_wait:
            time.sleep(0.1)
            sub_count_livo2 = self.reset_pose_pub_.get_subscription_count()
            sub_count_initial = self.initial_pose_pub_.get_subscription_count()
        
        if sub_count_livo2 == 0 or sub_count_initial == 0:
            self.get_logger().warning("⚠️ 没有订阅者连接到 /livo2/reset_pose 或 /initialpose，重置可能失败")
        else:
            self.get_logger().info(f"✅ 检测到 {sub_count_livo2} 个 /livo2/reset_pose 订阅者, {sub_count_initial} 个 /initialpose 订阅者")
        
        # 1. 重置 LIVO2 状态 (odom -> base_link)
        # 发送全零位姿，旨在清除累积误差和漂移
        reset_msg_livo = PoseWithCovarianceStamped()
        reset_msg_livo.header.frame_id = "map"
        reset_msg_livo.header.stamp = self.get_clock().now().to_msg()
        # 全 0 位置和朝向 (w=1.0)
        reset_msg_livo.pose.pose.orientation.w = 1.0
        # 协方差设为默认
        reset_msg_livo.pose.covariance = [0.0] * 36
        
        self.reset_pose_pub_.publish(reset_msg_livo)
        self.get_logger().info(f"✨ [Step 1] 发送 LIVO2 归零请求 (清除漂移)")
        
        # 2. 等待 LIVO2 状态稳定并更新 TF (给足够时间让 odom 回到原点)
        time.sleep(1.0)
        
        # 3. 重置 ICP 状态 (map -> odom)
        # 发送目标全局位姿，ICP 会计算 map -> odom 使得 map -> base 符合此位姿
        initial_msg = PoseWithCovarianceStamped()
        initial_msg.header.frame_id = "map"
        initial_msg.header.stamp = self.get_clock().now().to_msg()
        
        initial_msg.pose.pose.position.x = x
        initial_msg.pose.pose.position.y = y
        initial_msg.pose.pose.position.z = 0.0
        
        initial_msg.pose.pose.orientation.x = 0.0
        initial_msg.pose.pose.orientation.y = 0.0
        initial_msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        initial_msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        
        # 恢复默认协方差设置，允许 ICP 进行扫描匹配校正
        initial_msg.pose.covariance = [0.0] * 36
        initial_msg.pose.covariance[0] = 0.25   # x
        initial_msg.pose.covariance[7] = 0.25   # y
        initial_msg.pose.covariance[35] = 0.07  # yaw
        
        self.initial_pose_pub_.publish(initial_msg)
        self.get_logger().info(f"✨ [Step 2] 发送 ICP 初始化请求: x={x}, y={y} (map->odom)")
        
        self.get_logger().info(f"🔄 LIVO2 重置位姿完成")
    
    def _on_elevator_point_reached(self):
        """到达电梯间后的处理：启用电梯模式 + 触发切图"""
        # 等待导航线程启动并完成
        time.sleep(1.0)  # 等待导航开始
        
        # 监控导航状态，等待到达
        max_wait = 120  # 最多等待120秒
        start_time = time.time()
        while time.time() - start_time < max_wait:
            if self.navigator.state == NavigationState.WAITING:
                # 到达目标点
                self.get_logger().info("🛗 已到达电梯间，先触发切图再启用电梯模式")
                
                # 1. 先触发切图（让 map_switch 能正常工作）
                msg = String()
                msg.data = "True"
                self.map_switch_pub.publish(msg)
                self.get_logger().info("🗺️ 已发布切图触发信号到 /agent/switch")
                
                # 2. 等待切图处理
                time.sleep(1.0)
                
                # 3. 启用电梯模式（禁用 LIVO2 的 TF 发布）
                self._set_elevator_mode(True)
                
                return
            elif self.navigator.state == NavigationState.IDLE:
                # 导航失败或被取消
                self.get_logger().warning("⚠️ 电梯间导航失败/取消，跳过电梯模式")
                return
            
            time.sleep(0.5)
        
        self.get_logger().warning("⚠️ 等待到达电梯间超时")
    
    def _start_position_publisher(self):
        """启动位置信息定时发布线程"""
        def position_publish_loop():
            self.get_logger().info("🔄 位置信息发布线程已启动（每10秒发布一次）")
            
            while self.position_publish_running:
                try:
                    position_name = self.navigator.get_current_position_name()
                    self.send_cur_position(position_name)
                    
                    for _ in range(100):
                        if not self.position_publish_running:
                            break
                        time.sleep(0.1)
                    
                except Exception as e:
                    self.get_logger().error(f"❌ 位置发布错误: {e}")
                    time.sleep(1)
            
            self.get_logger().info("🛑 位置信息发布线程已停止")
        
        self.position_publish_thread = threading.Thread(target=position_publish_loop, daemon=True)
        self.position_publish_thread.start()

    def _test_switch_thread(self):
        """在独立线程中执行切图测试流程"""
        self.get_logger().info("🧪 [Thread] 开始执行切图测试流程")
        
        # 重置 ICP 状态
        self.icp_ready = False
        
        # 1. 触发切图
        msg = String()
        msg.data = "True"
        self.map_switch_pub.publish(msg)
        self.get_logger().info("🗺️ [Thread] 已发布切图触发信号到 /agent/switch")
        
        # 2. 等待 ICP 就绪
        # map_switch 在收到响应后会等待 500ms 再发布 /initialpose
        # ICP 需要额外时间完成对齐
        timeout = 20.0  # 增加到 20 秒
        start = time.time()
        self.get_logger().info(f"⏳ [Thread] 等待 ICP 就绪 (超时 {timeout}s)...")
        
        while not self.icp_ready and (time.time() - start) < timeout:
            time.sleep(0.1)  # 独立线程中直接 sleep，无需 spin
        
        if not self.icp_ready:
            self.get_logger().warning("⚠️ [Thread] ICP 初始化超时，强制继续执行")
        else:
            self.get_logger().info("✅ [Thread] ICP 初始化完成，准备启用电梯模式")
        
        # 3. 启用电梯模式
        success = self._set_elevator_mode(True)
        if success:
            self.get_logger().info("🛗 [Thread] 电梯模式启用成功")
            return True
        else:
            self.get_logger().error("❌ [Thread] 电梯模式启用失败")
            return False
            
    def _goto_a_floor_1_thread(self):
        """在独立线程中执行 A楼层点1流程"""
        self.get_logger().info("🛗 [Thread] 开始执行A楼层点1流程 (出电梯)")
        
        # 1. 禁用电梯模式
        success = self._set_elevator_mode(False)
        if success:
             self.get_logger().info("🛗 [Thread] 电梯模式已禁用")
        else:
             self.get_logger().warning("⚠️ [Thread] 电梯模式禁用失败/超时")
             
        # 2. 等待 LIVO2 恢复 (无需切图，直接重置位姿)
        time.sleep(1.0)
        
        # 3. 强制重置 LIVO2 位姿 (传入 A 楼层初始位姿)
        # map_switch.yaml: init_pose: [4.54, -3.59, 1.59]
        self._reset_livo2_pose(x=4.54, y=-3.59, yaw=1.59)
        time.sleep(0.5)
        
        # 4. 导航
        self.navigator.go_to_specific_point("A楼层测试点1", self.navigator.a_floor_point1, False)

    def _on_elevator_point_reached(self):
        """监控到达电梯间(B1)，然后自动触发切图流程"""
        self.get_logger().info("⏳ [Thread] 正在前往电梯间，到达后将自动触发切图...")
        
        # 等待导航状态变化 (从 GOING_TO_POINT 变为 WAITING/IDLE)
        # 简单起见，轮询检查
        while self.navigator.state == NavigationState.GOING_TO_POINT:
             time.sleep(0.5)
             
        # 检查最终状态
        if self.navigator.state == NavigationState.WAITING:
             self.get_logger().info("✅ 已到达电梯间，自动触发切图流程 (test_switch)")
             # 复用现有的 test_switch 逻辑
             switch_ok = self._test_switch_thread()
             if switch_ok:
                 self._mark_bootstrap_ready_for_main_route()
             else:
                 self.bootstrap_sequence_started = False
                 self.get_logger().warning("⚠️ 切图流程失败，首次引导未完成，可重新执行 start_guiding")
        else:
             self.bootstrap_sequence_started = False
             self.get_logger().warning(f"⚠️ 导航结束但状态为 {self.navigator.state}，未触发切图")
    
    def destroy_node(self):
        """清理资源"""
        self.position_publish_running = False
        if self.position_publish_thread is not None:
            self.position_publish_thread.join(timeout=2.0)
        
        if hasattr(self.motion_controller, '_send_move_command'):
            self.motion_controller._send_move_command(vx=0.0, vy=0.0, ωz=0.0, action_name="停止")
        
        self.navigator.stop_navigation()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    
    # 初始化通信
    try:
        ChannelFactoryInitialize(0, 'eno1')
    except Exception as e:
        print(f"⚠️  通信初始化失败，运动命令将使用模拟模式: {e}")
    
    node = AudioNavigationInterface()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("收到键盘中断信号")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
