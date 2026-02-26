import numpy as np
import math
from nav_msgs.msg import Odometry

# ================= 配置参数=================
EKF_CONFIG = {
    # --- 噪声参数 (协方差矩阵对角值) ---
    # Q: 过程噪声 [x, y, theta]
    "Q_pos":   0.001,  
    "Q_angle": 0.005, 

    # R: 观测噪声 (Odom)
    "R_odom_pos": 0.05,
    "R_odom_ang": 0.01,
    
    # 初始协方差
    "P_init_pos": 0.1,
    "P_init_ang": 0.1
}

# ================= 辅助函数: 角度处理 =================
def normalize_angle(angle):
    while angle > np.pi: angle -= 2.0 * np.pi
    while angle < -np.pi: angle += 2.0 * np.pi
    return angle

def quat2yaw(q):
    siny_cosp = 2 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)

# ================= 核心: 3-DOF Pose EKF 类 =================
class PoseEKF:
    def __init__(self, init_x, init_y, init_theta, config=None):
        # State: [x, y, theta]
        self.state = np.array([init_x, init_y, init_theta])
        
        # 如果没有传入 config，就给一个默认兜底 (防止报错)
        if config is None:
            config = {
                "Q_pos": 0.001, "Q_angle": 0.005,
                "R_odom_pos": 0.05, "R_odom_ang": 0.01,
                "P_init_pos": 0.1, "P_init_ang": 0.1
            }

        self.P = np.eye(3)
        self.P[0,0] = self.P[1,1] = config["P_init_pos"]
        self.P[2,2] = config["P_init_ang"]
        
        self.Q = np.eye(3)
        self.Q[0,0] = self.Q[1,1] = config["Q_pos"]
        self.Q[2,2] = config["Q_angle"]
        
        self.R_odom = np.eye(3)
        self.R_odom[0,0] = self.R_odom[1,1] = config["R_odom_pos"]
        self.R_odom[2,2] = config["R_odom_ang"]

    def predict(self, dist_step, d_theta):
        # 非线性预测模型: x + d*cos(th), y + d*sin(th)
        theta = self.state[2]
        mid_theta = theta + d_theta / 2.0 
        
        self.state[0] += dist_step * np.cos(mid_theta)
        self.state[1] += dist_step * np.sin(mid_theta)
        self.state[2] = normalize_angle(self.state[2] + d_theta)
        
        # 雅可比矩阵 F
        F = np.eye(3)
        F[0, 2] = -dist_step * np.sin(mid_theta)
        F[1, 2] =  dist_step * np.cos(mid_theta)
        
        self.P = np.dot(F, np.dot(self.P, F.T)) + self.Q

    def update(self, z, r_matrix=None):
        # 如果没有指定 R 矩阵，就用默认的
        if r_matrix is None:
            r_matrix = self.R_odom
            
        z = np.array(z)
        H = np.eye(3) 
        y = z - self.state
        y[2] = normalize_angle(y[2]) # 角度残差归一化
        
        S = np.dot(H, np.dot(self.P, H.T)) + r_matrix
        K = np.dot(self.P, np.dot(H.T, np.linalg.inv(S)))
        
        self.state = self.state + np.dot(K, y)
        self.state[2] = normalize_angle(self.state[2])
        
        I = np.eye(3)
        self.P = np.dot((I - np.dot(K, H)), self.P)
        return self.state

# ================= 标定计算逻辑 =================

def compute_umeyama_pose(src_pts, src_yaws, ref_pts, ref_yaws, enable_scale=False):
    # 1. 2D 位置对齐 (Umeyama)
    centroid_src = np.mean(src_pts, axis=0)
    centroid_ref = np.mean(ref_pts, axis=0)
    src_centered = src_pts - centroid_src
    ref_centered = ref_pts - centroid_ref
    H = np.dot(src_centered.T, ref_centered)
    U, S_vals, Vt = np.linalg.svd(H)
    D = np.eye(2)
    if np.linalg.det(np.dot(Vt.T, U.T)) < 0: D[1, 1] = -1
    R = np.dot(Vt.T, np.dot(D, U.T))
    
    scale = 1.0
    if enable_scale:
        numerator = np.sum(S_vals * np.diag(D))
        denominator = np.sum(np.square(src_centered))
        if denominator > 1e-9: scale = numerator / denominator
    t = centroid_ref - scale * np.dot(R, centroid_src)
    
    # 2. 角度对齐
    yaw_offset = math.atan2(R[1, 0], R[0, 0])
    
    return R, t, scale, yaw_offset
#这里有默认的参数！
def check_excitation(pts, duration, min_duration=10.0, min_spread=0.1, min_ratio=0.05):
    if duration < min_duration: return False, f"时间不足 ({duration:.1f}s)"
    if len(pts) < 5: return False, "点数过少"
    pts_centered = pts - np.mean(pts, axis=0)
    cov_matrix = np.cov(pts_centered, rowvar=False)
    eig_vals = np.linalg.eigvalsh(cov_matrix)
    if max(eig_vals) < 1e-6: return False, "静止不动"
    ratio = min(eig_vals) / max(eig_vals)
    if min(eig_vals) < min_spread: return False, "激励不足"
    if ratio < min_ratio: return False, "直线运动(无旋转)"
    return True, f"激励充分 (Time={duration:.1f}s)"

def apply_transform(point, yaw, R, t, s, y_off):
    point = np.array(point)
    if point.ndim == 1:
        # 单个点 [x, y]
        p_new = s * np.dot(R, point) + t # 注意这里矩阵乘法顺序，R * p + t
        y_new = normalize_angle(yaw + y_off)
        return p_new, y_new
    else:
        # 数组 [[x,y], [x,y]...]
        p_new = s * np.dot(point, R.T) + t
        y_new = yaw + y_off
        y_new = np.array([normalize_angle(y) for y in y_new])
        return p_new, y_new