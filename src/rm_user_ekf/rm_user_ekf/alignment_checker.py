import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from collections import deque
import numpy as np
import matplotlib.pyplot as plt
import math
import sys
import os
import time
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

# 复用工具箱
from .ekf_utils import compute_umeyama_pose, check_excitation, apply_transform, quat2yaw

class AlignmentChecker(Node):
    def __init__(self):
        super().__init__('alignment_checker')
        
        # ==========================================
        # 【在这里修改参数！所有开关都在这！】
        # ==========================================
        self.CONFIG = {
            "min_duration": 60.0,   # [秒] 最少采集多久的数据才开始计算
            "enable_scale": True,   # [开关] True=计算尺度(Scale), False=强制Scale为1.0
            
            # 运动激励阈值 (如果不容易触发，把下面两个数改小)
            "min_spread":   1.0,   # [米] XY平面运动幅度的最小值 (默认0.1)
            "min_ratio":    0.02,   # [比例] 特征值比率，越小越允许走直线 (默认0.05)
            
            # 保存路径
            "save_path":    "alignment_result.png"
        }
        # ==========================================
        
        self.get_logger().info(f"启动对齐验证工具... 目标时长: {self.CONFIG['min_duration']}s")
        self.get_logger().info(f"是否计算尺度: {self.CONFIG['enable_scale']}")
        self.get_logger().info("请控制机器人运动 (S形或转圈)...")

        # === 缓存 ===
        self.cache_len = 20000 # 加大缓存防止数据溢出
        self.buf_t265 = deque(maxlen=self.cache_len)
        self.buf_ref = deque(maxlen=self.cache_len)
        self.done = False 
        # === 计数器 ===
        self.check_timer = 0
        self.msg_count_t265 = 0
        self.msg_count_ref = 0
        self.last_status_log = 0.0
        # === 订阅 ===
        # self.sub_t265 = self.create_subscription(Odometry, '/camera/pose/sample', self.cb_t265, 10)
        # self.sub_ref = self.create_subscription(Odometry, '/Odometry', self.cb_ref, 10)
        # === 订阅  ===
        
        # 定义一个“尽力而为”的 QoS 配置
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # 订阅 T265 (通常只有传感器数据需要 Best Effort)
        self.sub_t265 = self.create_subscription(
            Odometry, 
            '/camera/pose/sample', 
            self.cb_t265, 
            qos_profile  # <--- 注意这里换成了 qos_profile
        )
        
        # 订阅 Ref (如果 Ref 也是 Best Effort 就用 qos_profile，如果是 Reliable 就用 10)
        # 既然报错里只提到了 /camera/pose/sample，Ref 我们先保持默认 (或者也改成 qos_profile 保险)
        self.sub_ref = self.create_subscription(
            Odometry, 
            '/Odometry', 
            self.cb_ref, 
            10 
        )

    def msg_to_data(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        yaw = quat2yaw(msg.pose.pose.orientation)
        return t, x, y, yaw

    def cb_t265(self, msg):
        if self.done: return
        if self.msg_count_t265 == 0:
            self.get_logger().info("收到第一帧 T265 数据，开始缓存...")
        self.msg_count_t265 += 1
        t, x, y, yaw = self.msg_to_data(msg)
        self.buf_t265.append((t, x, y, yaw))
        
        # === 修改这里：不要每次都 check_alignment ===
        self.check_timer += 1
        
        # 每 100 帧 (大约 0.5秒) 才检查一次，平时只管存数据
        if self.check_timer % 100 == 0:
            self.check_alignment()

    def cb_ref(self, msg):
        if self.done: return
        if self.msg_count_ref == 0:
            self.get_logger().info("收到第一帧参考里程计数据，开始缓存...")
        self.msg_count_ref += 1
        t, x, y, yaw = self.msg_to_data(msg)
        self.buf_ref.append((t, x, y, yaw))

    def should_log_status(self, interval=2.0):
        now = time.time()
        if now - self.last_status_log > interval:
            self.last_status_log = now
            return True
        return False

    def check_alignment(self):
        if len(self.buf_t265) < 100 or len(self.buf_ref) < 20:
            if self.should_log_status():
                self.get_logger().info(
                    f"[诊断] 缓存不足，继续等待... T265={len(self.buf_t265)} (>=100?) "
                    f"Ref={len(self.buf_ref)} (>=20?)"
                )
            return

        t265_arr = np.array(self.buf_t265)
        ref_arr = np.array(self.buf_ref)
        
        duration = t265_arr[-1, 0] - t265_arr[0, 0]
        
        # 1. 使用配置里的时间参数
        if duration < self.CONFIG['min_duration']:
            if self.should_log_status():
                self.get_logger().info(
                    f"[诊断] 数据时长不足: {duration:.1f}s / 目标 {self.CONFIG['min_duration']}s "
                    f"(T265={len(self.buf_t265)}, Ref={len(self.buf_ref)})"
                )
            return 

        # 粗略同步
        synced_src_p, synced_src_y = [], []
        synced_ref_p, synced_ref_y = [], []
        src_times = t265_arr[:, 0]
        
        for row in ref_arr:
            t_ref = row[0]
            idx = np.searchsorted(src_times, t_ref)
            if idx < len(src_times):
                if abs(src_times[idx] - t_ref) < 0.1:
                    synced_ref_p.append(row[1:3])
                    synced_ref_y.append(row[3])
                    synced_src_p.append(t265_arr[idx, 1:3])
                    synced_src_y.append(t265_arr[idx, 3])
        
        if len(synced_src_p) < 10:
            if self.should_log_status():
                self.get_logger().warn(
                    f"[诊断] 同步后的有效点过少: {len(synced_src_p)} (<10)。"
                    f" 请检查两路时间同步/频率，当前缓存 T265={len(self.buf_t265)} Ref={len(self.buf_ref)}"
                )
            return

        # 2. 使用配置里的阈值参数
        ok, reason = check_excitation(
            np.array(synced_src_p), duration, 
            min_duration=self.CONFIG['min_duration'],
            min_spread=self.CONFIG['min_spread'],
            min_ratio=self.CONFIG['min_ratio']
        )
        
        if not ok:
            if self.should_log_status():
                self.get_logger().info(
                    f"[诊断] 采集数据中 ({duration:.1f}s)... {reason}; "
                    f"已同步点数: {len(synced_src_p)}, T265原始: {len(self.buf_t265)}, Ref原始: {len(self.buf_ref)}"
                )
            return

        # 3. 计算 (使用配置里的 Scale 开关)
        self.get_logger().info("数据满足要求，计算中...")
        R, t, s, y_off = compute_umeyama_pose(
            np.array(synced_src_p), np.array(synced_src_y),
            np.array(synced_ref_p), np.array(synced_ref_y),
            enable_scale=self.CONFIG['enable_scale']
        )

        if R is not None:
            self.done = True
            # ==========================================
            # 打印结果
            # ==========================================
            print("\n" + "="*40)
            print(f" >>> 对齐计算结果 (Alignment Result) <<<")
            print(f" Scale (尺度)    : {s:.6f}")
            print(f" Yaw Off (偏航角): {math.degrees(y_off):.4f} 度 ({y_off:.4f} rad)")
            print(f" Trans X (平移X) : {t[0]:.4f} m")
            print(f" Trans Y (平移Y) : {t[1]:.4f} m")
            print("="*40 + "\n")
            # ==========================================
            self.visualize(t265_arr, ref_arr, R, t, s, y_off)
            rclpy.shutdown()
            sys.exit(0)

    def visualize(self, t265_full, ref_full, R, t, s, y_off):
        pts_raw = t265_full[:, 1:3]
        yaws_raw = t265_full[:, 3]
        pts_aligned, _ = apply_transform(pts_raw, yaws_raw, R, t, s, y_off)

        # 绘图逻辑
        fig, ax = plt.subplots(figsize=(10, 8))
        ax.plot(ref_full[:, 1], ref_full[:, 2], 'k-', linewidth=3, label='Ref (Truth)', alpha=0.6)
        ax.plot(pts_aligned[:, 0], pts_aligned[:, 1], 'g--', linewidth=2, label='T265 (Aligned)')
        ax.scatter(pts_aligned[0,0], pts_aligned[0,1], marker='o', c='g', label='Start')
        
        info_text = (f"Scale: {s:.4f}\nYaw Off: {math.degrees(y_off):.2f}\nTrans: {t}")
        ax.text(0.05, 0.95, info_text, transform=ax.transAxes, bbox=dict(facecolor='wheat', alpha=0.5))
        
        ax.set_title(f"Alignment Check (Time > {self.CONFIG['min_duration']}s)")
        ax.axis('equal')
        ax.legend()
        ax.grid(True)

        try:
            plt.savefig(self.CONFIG['save_path'])
            self.get_logger().info(f"图片保存成功: {self.CONFIG['save_path']}")
        except Exception as e:
            self.get_logger().error(f"保存失败: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = AlignmentChecker()
    try:
        rclpy.spin(node)
    except SystemExit: pass
    except: pass
    finally:
        if rclpy.ok(): rclpy.shutdown()

if __name__ == '__main__':
    main()
