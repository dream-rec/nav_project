import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from collections import deque
import numpy as np
import math
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from .ekf_utils import PoseEKF, compute_umeyama_pose, check_excitation, apply_transform, quat2yaw, normalize_angle, EKF_CONFIG

class FusionNode(Node):
    def __init__(self):
        super().__init__('fusion_node')
        
        # ================== 1. 参数声明与获取 ==================
        self.declare_parameter('calibration_only', False)
        self.declare_parameter('min_duration', 10.0)
        self.declare_parameter('enable_scale', True)
        self.declare_parameter('min_spread', 0.1)
        self.declare_parameter('min_ratio', 0.02)
        
        # 目标频率参数
        self.declare_parameter('target_freq', 50.0) 

        self.calibration_only = self.get_parameter('calibration_only').value
        self.min_duration = self.get_parameter('min_duration').value
        self.enable_scale = self.get_parameter('enable_scale').value
        self.min_spread = self.get_parameter('min_spread').value
        self.min_ratio = self.get_parameter('min_ratio').value
        self.target_freq = self.get_parameter('target_freq').value

        mode_str = "【仅标定模式】" if self.calibration_only else "【标定+融合模式】"
        self.get_logger().info("=" * 50)
        self.get_logger().info(f"启动 EKF 节点... 模式: {mode_str}")
        self.get_logger().info(f"配置: EKF频率={self.target_freq}Hz, 自动尺度={self.enable_scale}")
        self.get_logger().info(f"标定时长: {self.min_duration}s")
        self.get_logger().info("=" * 50)

        # ================== 2. 内部状态与缓存 ==================
        self.topic_t265 = '/camera/pose/sample'
        self.topic_ref = '/Odometry'
        
        self.cache_len = 20000 
        self.is_initialized = False
        self.ekf = None
        self.check_timer = 0 
        
        self.buf_t265 = deque(maxlen=self.cache_len)
        self.buf_ref = deque(maxlen=self.cache_len)
        
        self.prev_t265_pose = None 
        self.prev_t265_time = 0.0
        
        self.T_align = {"R": None, "t": None, "s": 1.0, "yaw_off": 0.0}

        # 频率控制变量
        self.pub_interval = 1.0 / self.target_freq
        self.last_ekf_time = 0.0
        self.accum_dist = 0.0
        self.accum_d_theta = 0.0

        # ================== 3. ROS 通讯 ==================
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        self.sub_t265 = self.create_subscription(
            Odometry, self.topic_t265, self.cb_t265, qos_profile)
        
        self.sub_ref = self.create_subscription(
            Odometry, self.topic_ref, self.cb_ref, 10)
            
        self.pub_odom = self.create_publisher(Odometry, '/odometry/filtered', 10)
        self.pub_aligned = self.create_publisher(Odometry, '/odometry/t265_aligned', 10)

        self.get_logger().info("等待 T265 和 Ref 数据以进行初始化 (请控制机器人运动)...")

    # ================== 辅助：从 Msg 提取数据 ==================
    def msg_to_data(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        yaw = quat2yaw(msg.pose.pose.orientation)
        return t, x, y, yaw

    # ================== 回调：T265 (高频源 -> 降频处理) ==================
    def cb_t265(self, msg):
        t, x, y, yaw = self.msg_to_data(msg)
        current_pose = np.array([x, y, yaw])

        # 1. 未初始化阶段
        if not self.is_initialized:
            self.buf_t265.append((t, x, y, yaw))
            self.check_timer += 1
            if self.check_timer % 100 == 0:
                self.try_initialize()
            
            self.prev_t265_pose = current_pose
            self.prev_t265_time = t
            self.last_ekf_time = t 
            return

        # 2. 已初始化，计算增量
        dt_frame = t - self.prev_t265_time
        
        # 异常跳变检测
        if dt_frame > 1.0: 
            self.prev_t265_pose = current_pose
            self.prev_t265_time = t
            self.accum_dist = 0.0
            self.accum_d_theta = 0.0
            return

        # 计算当前帧相对于上一帧的位移和旋转
        step_dist = np.linalg.norm(current_pose[:2] - self.prev_t265_pose[:2])
        step_d_theta = normalize_angle(current_pose[2] - self.prev_t265_pose[2])
        
        # 应用尺度修正
        step_dist *= self.T_align['s']

        # 累积增量
        self.accum_dist += step_dist
        self.accum_d_theta += step_d_theta

        # 更新 prev 记录
        self.prev_t265_pose = current_pose
        self.prev_t265_time = t

        # 频率检查，到达发布间隔时执行EKF
        if (t - self.last_ekf_time) >= self.pub_interval:
            
            # 1. 执行 EKF 预测
            self.ekf.predict(self.accum_dist, self.accum_d_theta)
            
            # 2. 发布 EKF 结果
            self.publish_odom(msg.header, self.ekf.state)
            
            # 3. 发布对齐后的 T265 (可视化用)
            self.publish_aligned_debug(msg.header, current_pose)

            # 4. 重置累积器 & 更新时间
            self.accum_dist = 0.0
            self.accum_d_theta = 0.0
            self.last_ekf_time = t

    # ================== 辅助：发布对齐调试信息 ==================
    def publish_aligned_debug(self, header, current_pose):
        p_aligned, y_aligned = apply_transform(
            current_pose[:2], 
            current_pose[2],
            self.T_align['R'], 
            self.T_align['t'], 
            self.T_align['s'], 
            self.T_align['yaw_off']
        )
        msg_align = Odometry()
        msg_align.header.stamp = header.stamp
        msg_align.header.frame_id = "odom"
        msg_align.child_frame_id = "t265_aligned_debug"
        msg_align.pose.pose.position.x = p_aligned[0]
        msg_align.pose.pose.position.y = p_aligned[1]
        msg_align.pose.pose.position.z = 0.0
        half_yaw = y_aligned * 0.5
        msg_align.pose.pose.orientation.w = math.cos(half_yaw)
        msg_align.pose.pose.orientation.z = math.sin(half_yaw)
        self.pub_aligned.publish(msg_align)

    # ================== 回调：Ref (低频更新) ==================
    def cb_ref(self, msg):
        t, x, y, yaw = self.msg_to_data(msg)
        
        # 1. 未初始化阶段：存数据 + 透传原始里程计
        if not self.is_initialized:
            self.buf_ref.append((t, x, y, yaw))
            # 标定期间透传原始里程计，确保Nav2有数据
            self.pub_odom.publish(msg)
            return
        
        # 2. 已初始化：EKF更新
        z = np.array([x, y, yaw])
        self.ekf.update(z)
        
    # ================== 初始化逻辑 ==================
    def try_initialize(self):
        if len(self.buf_t265) < 100 or len(self.buf_ref) < 20:
            return
            
        t265_data = np.array(self.buf_t265)
        ref_data = np.array(self.buf_ref)
        duration = t265_data[-1, 0] - t265_data[0, 0]
        
        if duration < self.min_duration:
            return

        # 1. 同步数据 (简单最近邻)
        synced_src_p = []
        synced_src_y = []
        synced_ref_p = []
        synced_ref_y = []
        src_times = t265_data[:, 0]
        
        for row in ref_data:
            t_ref = row[0]
            idx = np.searchsorted(src_times, t_ref)
            if idx < len(src_times):
                dt = abs(src_times[idx] - t_ref)
                if dt < 0.1:
                    synced_ref_p.append(row[1:3])
                    synced_ref_y.append(row[3])
                    synced_src_p.append(t265_data[idx, 1:3])
                    synced_src_y.append(t265_data[idx, 3])

        if len(synced_src_p) < 10:
            return

        # 2. 检查激励
        is_good, reason = check_excitation(
            np.array(synced_src_p), duration,
            min_duration=self.min_duration,
            min_spread=self.min_spread,
            min_ratio=self.min_ratio
        )
        
        if not is_good:
            if int(duration) % 5 == 0 and abs(duration - int(duration)) < 0.05:
                self.get_logger().warn(f"等待初始化: {reason}")
            return

        # 3. 计算对齐参数
        self.get_logger().info(f"激励满足 ({reason})，开始计算对齐参数...")
        R, t, s, y_off = compute_umeyama_pose(
            np.array(synced_src_p), np.array(synced_src_y),
            np.array(synced_ref_p), np.array(synced_ref_y),
            enable_scale=self.enable_scale
        )
        
        if R is not None:
            # 打印详细标定结果
            self.get_logger().info("=" * 50)
            self.get_logger().info("标定成功！")
            self.get_logger().info(f"  Scale:   {s:.4f}")
            self.get_logger().info(f"  Trans:   [{t[0]:.4f}, {t[1]:.4f}]")
            self.get_logger().info(f"  YawOff:  {math.degrees(y_off):.2f} deg")
            self.get_logger().info("=" * 50)

            if self.calibration_only:
                self.get_logger().info("当前为 [仅标定模式]。标定结束，不再启动 EKF。")
                self.buf_t265.clear()
                self.buf_ref.clear()
                return

            # 保存对齐参数
            self.T_align["R"] = R
            self.T_align["t"] = t
            self.T_align["s"] = s
            self.T_align["yaw_off"] = y_off
            
            # 初始化 EKF
            last_ref = ref_data[-1]
            self.ekf = PoseEKF(last_ref[1], last_ref[2], last_ref[3])
            
            self.is_initialized = True
            
            # 初始化计时器
            self.last_ekf_time = t265_data[-1, 0]
            self.accum_dist = 0.0
            self.accum_d_theta = 0.0
            
            self.get_logger().info(f"EKF 引擎启动！(Target: {self.target_freq}Hz)")
            self.get_logger().info("开始发布 /odometry/filtered ...")
            
            # 清空缓存节省内存
            self.buf_t265.clear()
            self.buf_ref.clear()

    # ================== 发布逻辑 ==================
    def publish_odom(self, header, state):
        msg = Odometry()
        msg.header.stamp = header.stamp
        msg.header.frame_id = "odom" 
        msg.child_frame_id = "base_link_fusion"
        
        msg.pose.pose.position.x = state[0]
        msg.pose.pose.position.y = state[1]
        msg.pose.pose.position.z = 0.0
        
        # Yaw 转 Quaternion
        half_yaw = state[2] * 0.5
        msg.pose.pose.orientation.w = math.cos(half_yaw)
        msg.pose.pose.orientation.z = math.sin(half_yaw)
        msg.pose.pose.orientation.x = 0.0
        msg.pose.pose.orientation.y = 0.0
        
        # 协方差
        msg.pose.covariance[0] = self.ekf.P[0,0]
        msg.pose.covariance[7] = self.ekf.P[1,1]
        msg.pose.covariance[35] = self.ekf.P[2,2]
        
        self.pub_odom.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = FusionNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()