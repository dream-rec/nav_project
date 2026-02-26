#!/usr/bin/env python3
"""
轨迹对比与评测脚本 - 对比多条轨迹与 Ground Truth
计算 ATE (绝对轨迹误差) 和 RPE (相对位姿误差)
"""

import numpy as np
import matplotlib.pyplot as plt
import matplotlib
import argparse
import os
from typing import List, Tuple, Optional
from scipy.spatial.transform import Rotation

# 配置中文字体
plt.rcParams['font.sans-serif'] = ['WenQuanYi Micro Hei', 'DejaVu Sans', 'SimHei', 'Arial Unicode MS']
plt.rcParams['axes.unicode_minus'] = False


def load_tum_trajectory(filepath: str) -> np.ndarray:
    """
    加载 TUM 格式轨迹文件
    返回: Nx8 数组 [timestamp, x, y, z, qx, qy, qz, qw]
    """
    data = []
    with open(filepath, 'r') as f:
        for line in f:
            line = line.strip()
            if line.startswith('#') or not line:
                continue
            values = line.split()
            if len(values) >= 8:
                data.append([float(v) for v in values[:8]])
    return np.array(data)


def downsample_trajectory(traj: np.ndarray, target_hz: float = 10.0) -> np.ndarray:
    """
    将轨迹下采样到指定频率
    target_hz: 目标频率 (Hz)
    """
    if len(traj) < 2:
        return traj
    
    # 计算当前频率
    timestamps = traj[:, 0]
    duration = timestamps[-1] - timestamps[0]
    current_hz = len(traj) / duration if duration > 0 else 0
    
    # 添加 20% 容差，避免对接近目标频率的轨迹进行不必要的下采样
    if current_hz <= target_hz * 1.2:
        print(f"  跳过下采样: {len(traj)} 点 @ {current_hz:.1f}Hz (目标 {target_hz:.1f}Hz)")
        return traj
    
    # 计算采样间隔
    target_interval = 1.0 / target_hz
    
    # 按时间间隔选择点
    downsampled = [traj[0]]
    last_time = timestamps[0]
    
    for i in range(1, len(traj)):
        if timestamps[i] - last_time >= target_interval:
            downsampled.append(traj[i])
            last_time = timestamps[i]
    
    result = np.array(downsampled)
    print(f"  下采样: {len(traj)} 点 @ {current_hz:.1f}Hz -> {len(result)} 点 @ {target_hz:.1f}Hz")
    return result


def align_trajectories_by_time(traj1: np.ndarray, traj2: np.ndarray, 
                                max_diff: float = 0.1) -> Tuple[np.ndarray, np.ndarray]:
    """
    根据时间戳对齐两条轨迹
    """
    aligned1, aligned2 = [], []
    
    for i, t1 in enumerate(traj1[:, 0]):
        idx = np.argmin(np.abs(traj2[:, 0] - t1))
        if np.abs(traj2[idx, 0] - t1) < max_diff:
            aligned1.append(traj1[i])
            aligned2.append(traj2[idx])
    
    return np.array(aligned1), np.array(aligned2)


def compute_path_length(traj: np.ndarray) -> np.ndarray:
    """计算轨迹的累积路径长度"""
    positions = traj[:, 1:4]  # x, y, z
    diffs = np.diff(positions, axis=0)
    distances = np.linalg.norm(diffs, axis=1)
    cumulative = np.concatenate([[0], np.cumsum(distances)])
    return cumulative


def resample_trajectory_by_progress(traj: np.ndarray, num_points: int) -> np.ndarray:
    """
    按路径进度重采样轨迹到指定点数
    保证起点和终点保留，中间点均匀分布在路径上
    """
    from scipy.interpolate import interp1d
    
    # 计算累积路径长度作为进度
    path_lengths = compute_path_length(traj)
    total_length = path_lengths[-1]
    
    if total_length == 0:
        return traj[:num_points] if len(traj) >= num_points else traj
    
    # 归一化进度 [0, 1]
    progress = path_lengths / total_length
    
    # 目标进度（均匀分布）
    target_progress = np.linspace(0, 1, num_points)
    
    # 对每个维度进行插值
    resampled = np.zeros((num_points, traj.shape[1]))
    
    for col in range(traj.shape[1]):
        if col == 0:
            # 时间戳：线性插值
            interp_func = interp1d(progress, traj[:, col], kind='linear', fill_value='extrapolate')
        else:
            # 位置和四元数：线性插值
            interp_func = interp1d(progress, traj[:, col], kind='linear', fill_value='extrapolate')
        resampled[:, col] = interp_func(target_progress)
    
    return resampled


def align_by_path_progress(traj: np.ndarray, gt: np.ndarray, num_points: int = None) -> Tuple[np.ndarray, np.ndarray]:
    """
    按路径进度对齐两条轨迹
    将两条轨迹都重采样到相同的点数，确保起点对起点、终点对终点
    
    num_points: 目标点数，默认使用较短轨迹的点数
    """
    if num_points is None:
        num_points = min(len(traj), len(gt))
    
    resampled_traj = resample_trajectory_by_progress(traj, num_points)
    resampled_gt = resample_trajectory_by_progress(gt, num_points)
    
    print(f"  路径进度对齐: 轨迹 {len(traj)} -> {num_points}, GT {len(gt)} -> {num_points}")
    
    return resampled_traj, resampled_gt


def align_by_nearest_neighbor(traj: np.ndarray, gt: np.ndarray, 
                               initial_align: bool = True) -> Tuple[np.ndarray, np.ndarray]:
    """
    最近邻匹配：对轨迹中的每个点，在 GT 中找空间上最近的点进行配对
    
    initial_align: 是否先将轨迹起点平移对齐到 GT 起点
    返回: (原始轨迹, 匹配的GT点)，两者长度相同
    """
    # 提取位置
    traj_pos = traj[:, 1:4].copy()  # x, y, z
    gt_pos = gt[:, 1:4].copy()
    
    # 初始对齐：将轨迹起点平移到 GT 起点
    if initial_align:
        offset = gt_pos[0] - traj_pos[0]
        traj_pos = traj_pos + offset
        print(f"  初始平移对齐: offset = ({offset[0]:.3f}, {offset[1]:.3f}, {offset[2]:.3f})")
    
    # 对轨迹中的每个点，在 GT 中找最近点
    matched_gt_indices = []
    for i, pos in enumerate(traj_pos):
        distances = np.linalg.norm(gt_pos - pos, axis=1)
        nearest_idx = np.argmin(distances)
        matched_gt_indices.append(nearest_idx)
    
    # 构造匹配的 GT 数组
    matched_gt = gt[matched_gt_indices]
    
    # 将平移后的轨迹位置写回
    aligned_traj = traj.copy()
    if initial_align:
        aligned_traj[:, 1:4] = traj_pos
    
    # 统计匹配信息
    unique_gt_used = len(set(matched_gt_indices))
    avg_dist = np.mean([np.linalg.norm(traj_pos[i] - gt_pos[matched_gt_indices[i]]) 
                       for i in range(len(traj_pos))])
    print(f"  最近邻匹配: 轨迹 {len(traj)} 点 -> GT 使用 {unique_gt_used}/{len(gt)} 个唯一点")
    print(f"  平均匹配距离: {avg_dist:.4f} m")
    
    return aligned_traj, matched_gt


def compute_ate(estimated: np.ndarray, ground_truth: np.ndarray) -> dict:
    """
    计算绝对轨迹误差 (ATE)
    """
    # 只使用 x, y, z 位置
    est_pos = estimated[:, 1:4]
    gt_pos = ground_truth[:, 1:4]
    
    # 计算欧氏距离误差
    errors = np.linalg.norm(est_pos - gt_pos, axis=1)
    
    return {
        'rmse': np.sqrt(np.mean(errors**2)),
        'mean': np.mean(errors),
        'median': np.median(errors),
        'std': np.std(errors),
        'max': np.max(errors),
        'min': np.min(errors),
        'errors': errors
    }


def compute_smoothness(traj: np.ndarray) -> dict:
    """
    计算轨迹平滑度指标
    基于 Jerk (加速度变化率) 来评估抖动程度
    """
    # 提取位置和时间戳
    timestamps = traj[:, 0]
    positions = traj[:, 1:4]  # x, y, z
    
    if len(traj) < 4:
        return {'jerk_mean': 0, 'jerk_max': 0, 'velocity_std': 0}
    
    # 计算时间间隔
    dt = np.diff(timestamps)
    dt[dt == 0] = 1e-6  # 避免除零
    
    # 计算速度 (m/s)
    velocity = np.diff(positions, axis=0) / dt[:, np.newaxis]
    velocity_magnitude = np.linalg.norm(velocity, axis=1)
    
    # 计算加速度 (m/s^2)
    dt2 = dt[:-1]
    acceleration = np.diff(velocity, axis=0) / dt2[:, np.newaxis]
    acceleration_magnitude = np.linalg.norm(acceleration, axis=1)
    
    # 计算 Jerk (m/s^3) - 加速度变化率
    dt3 = dt2[:-1]
    jerk = np.diff(acceleration, axis=0) / dt3[:, np.newaxis]
    jerk_magnitude = np.linalg.norm(jerk, axis=1)
    
    return {
        'velocity_mean': np.mean(velocity_magnitude),
        'velocity_std': np.std(velocity_magnitude),
        'acceleration_mean': np.mean(acceleration_magnitude),
        'acceleration_std': np.std(acceleration_magnitude),
        'jerk_mean': np.mean(jerk_magnitude),
        'jerk_std': np.std(jerk_magnitude),
        'jerk_max': np.max(jerk_magnitude),
        'jerk_rms': np.sqrt(np.mean(jerk_magnitude**2))
    }


def compute_rpe(estimated: np.ndarray, ground_truth: np.ndarray, 
                delta: int = 1) -> dict:
    """
    计算相对位姿误差 (RPE)
    delta: 帧间隔
    """
    trans_errors = []
    rot_errors = []
    
    for i in range(len(estimated) - delta):
        # 估计轨迹的相对变换
        est_pos1 = estimated[i, 1:4]
        est_pos2 = estimated[i + delta, 1:4]
        est_delta_trans = est_pos2 - est_pos1
        
        # GT 轨迹的相对变换
        gt_pos1 = ground_truth[i, 1:4]
        gt_pos2 = ground_truth[i + delta, 1:4]
        gt_delta_trans = gt_pos2 - gt_pos1
        
        # 平移误差
        trans_error = np.linalg.norm(est_delta_trans - gt_delta_trans)
        trans_errors.append(trans_error)
        
        # 旋转误差
        est_quat1 = estimated[i, 4:8]
        est_quat2 = estimated[i + delta, 4:8]
        gt_quat1 = ground_truth[i, 4:8]
        gt_quat2 = ground_truth[i + delta, 4:8]
        
        try:
            est_r1 = Rotation.from_quat(est_quat1)
            est_r2 = Rotation.from_quat(est_quat2)
            gt_r1 = Rotation.from_quat(gt_quat1)
            gt_r2 = Rotation.from_quat(gt_quat2)
            
            est_delta_r = est_r1.inv() * est_r2
            gt_delta_r = gt_r1.inv() * gt_r2
            
            rot_error_r = est_delta_r.inv() * gt_delta_r
            rot_error = np.abs(rot_error_r.magnitude())
            rot_errors.append(np.degrees(rot_error))
        except:
            rot_errors.append(0.0)
    
    trans_errors = np.array(trans_errors)
    rot_errors = np.array(rot_errors)
    
    return {
        'trans_rmse': np.sqrt(np.mean(trans_errors**2)),
        'trans_mean': np.mean(trans_errors),
        'rot_rmse': np.sqrt(np.mean(rot_errors**2)),
        'rot_mean': np.mean(rot_errors),
        'trans_errors': trans_errors,
        'rot_errors': rot_errors
    }


def align_trajectory_to_gt(estimated: np.ndarray, ground_truth: np.ndarray) -> np.ndarray:
    """
    使用 Umeyama 方法将估计轨迹对齐到 GT（可选 SE3 对齐）
    """
    est_pos = estimated[:, 1:4].T  # 3xN
    gt_pos = ground_truth[:, 1:4].T  # 3xN
    
    # 计算质心
    est_mean = np.mean(est_pos, axis=1, keepdims=True)
    gt_mean = np.mean(gt_pos, axis=1, keepdims=True)
    
    # 去质心
    est_centered = est_pos - est_mean
    gt_centered = gt_pos - gt_mean
    
    # SVD 求解最优旋转
    H = est_centered @ gt_centered.T
    U, S, Vt = np.linalg.svd(H)
    R = Vt.T @ U.T
    
    # 确保是正交旋转矩阵
    if np.linalg.det(R) < 0:
        Vt[-1, :] *= -1
        R = Vt.T @ U.T
    
    # 计算平移
    t = gt_mean - R @ est_mean
    
    # 应用变换
    aligned_pos = (R @ est_pos + t).T
    
    aligned = estimated.copy()
    aligned[:, 1:4] = aligned_pos
    
    return aligned


def plot_trajectories_2d(trajectories: List[np.ndarray], 
                         labels: List[str],
                         gt: Optional[np.ndarray] = None,
                         output_path: str = 'trajectory_comparison.png'):
    """
    绘制 2D 轨迹俯视图
    """
    plt.figure(figsize=(12, 10))
    
    colors = ['#2196F3', '#FF5722', '#4CAF50', '#9C27B0', '#FF9800']
    
    # 先绘制轨迹
    for i, (traj, label) in enumerate(zip(trajectories, labels)):
        color = colors[i % len(colors)]
        plt.plot(traj[:, 1], traj[:, 2], color=color, linewidth=2, 
                label=label, alpha=0.8)
    
    # 再绘制 GT（在最上层）
    if gt is not None:
        plt.plot(gt[:, 1], gt[:, 2], 'k-', linewidth=3, label='Ground Truth', alpha=0.8)
        plt.scatter(gt[0, 1], gt[0, 2], c='green', s=200, marker='o', zorder=5, label='Start')
        plt.scatter(gt[-1, 1], gt[-1, 2], c='red', s=200, marker='s', zorder=5, label='End')
    
    plt.xlabel('X (m)', fontsize=14)
    plt.ylabel('Y (m)', fontsize=14)
    plt.title('Trajectory Comparison (Top View)', fontsize=16)
    plt.legend(fontsize=12)
    plt.grid(True, alpha=0.3)
    plt.axis('equal')
    plt.tight_layout()
    plt.savefig(output_path, dpi=150, bbox_inches='tight')
    plt.close()
    print(f"轨迹对比图已保存: {output_path}")


def plot_error_curves(ate_results: List[dict], 
                      labels: List[str],
                      output_path: str = 'error_curves.png'):
    """
    绘制误差曲线图
    """
    fig, axes = plt.subplots(2, 1, figsize=(14, 10))
    
    colors = ['#2196F3', '#FF5722', '#4CAF50', '#9C27B0', '#FF9800']
    
    # 绘制 ATE 误差曲线
    ax1 = axes[0]
    for i, (result, label) in enumerate(zip(ate_results, labels)):
        color = colors[i % len(colors)]
        errors = result['errors']
        ax1.plot(errors, color=color, linewidth=1.5, label=f"{label} (RMSE={result['rmse']:.4f}m)")
    
    ax1.set_xlabel('Frame Index', fontsize=12)
    ax1.set_ylabel('Position Error (m)', fontsize=12)
    ax1.set_title('Absolute Trajectory Error (ATE)', fontsize=14)
    ax1.legend(fontsize=10)
    ax1.grid(True, alpha=0.3)
    
    # 绘制误差统计柱状图
    ax2 = axes[1]
    x = np.arange(len(labels))
    width = 0.35
    
    rmse_values = [r['rmse'] for r in ate_results]
    mean_values = [r['mean'] for r in ate_results]
    
    bars1 = ax2.bar(x - width/2, rmse_values, width, label='RMSE', color='#2196F3')
    bars2 = ax2.bar(x + width/2, mean_values, width, label='Mean', color='#FF5722')
    
    ax2.set_ylabel('Error (m)', fontsize=12)
    ax2.set_title('Error Statistics Comparison', fontsize=14)
    ax2.set_xticks(x)
    ax2.set_xticklabels(labels, fontsize=11)
    ax2.legend(fontsize=10)
    ax2.grid(True, alpha=0.3, axis='y')
    
    # 添加数值标签
    for bar in bars1:
        height = bar.get_height()
        ax2.annotate(f'{height:.4f}',
                    xy=(bar.get_x() + bar.get_width() / 2, height),
                    xytext=(0, 3), textcoords="offset points",
                    ha='center', va='bottom', fontsize=9)
    for bar in bars2:
        height = bar.get_height()
        ax2.annotate(f'{height:.4f}',
                    xy=(bar.get_x() + bar.get_width() / 2, height),
                    xytext=(0, 3), textcoords="offset points",
                    ha='center', va='bottom', fontsize=9)
    
    plt.tight_layout()
    plt.savefig(output_path, dpi=150, bbox_inches='tight')
    plt.close()
    print(f"误差曲线图已保存: {output_path}")


def print_statistics(ate_results: List[dict], rpe_results: List[dict], 
                     labels: List[str], smoothness_results: List[dict] = None):
    """
    打印统计信息
    """
    print("\n" + "="*70)
    print("轨迹评测结果")
    print("="*70)
    
    for i, label in enumerate(labels):
        ate = ate_results[i]
        rpe = rpe_results[i]
        
        print(f"\n【{label}】")
        print("-"*50)
        print("ATE (绝对轨迹误差):")
        print(f"  RMSE:   {ate['rmse']:.6f} m")
        print(f"  Mean:   {ate['mean']:.6f} m")
        print(f"  Median: {ate['median']:.6f} m")
        print(f"  Std:    {ate['std']:.6f} m")
        print(f"  Max:    {ate['max']:.6f} m")
        print(f"  Min:    {ate['min']:.6f} m")
        
        print("RPE (相对位姿误差):")
        print(f"  平移 RMSE: {rpe['trans_rmse']:.6f} m")
        print(f"  平移 Mean: {rpe['trans_mean']:.6f} m")
        print(f"  旋转 RMSE: {rpe['rot_rmse']:.6f} °")
        print(f"  旋转 Mean: {rpe['rot_mean']:.6f} °")
        
        if smoothness_results and i < len(smoothness_results):
            sm = smoothness_results[i]
            print("Smoothness (平滑度):")
            print(f"  平均速度:     {sm['velocity_mean']:.4f} m/s")
            print(f"  速度标准差:   {sm['velocity_std']:.4f} m/s")
            print(f"  Jerk Mean:    {sm['jerk_mean']:.4f} m/s³")
            print(f"  Jerk RMS:     {sm['jerk_rms']:.4f} m/s³ (越小越平滑)")
            print(f"  Jerk Max:     {sm['jerk_max']:.4f} m/s³")
    
    print("\n" + "="*70)
    
    # 对比总结
    if len(labels) >= 2:
        print("\n【对比总结】")
        ate_rmse = [r['rmse'] for r in ate_results]
        best_idx = np.argmin(ate_rmse)
        improvement = (max(ate_rmse) - min(ate_rmse)) / max(ate_rmse) * 100
        
        print(f"最优: {labels[best_idx]} (ATE RMSE = {ate_rmse[best_idx]:.6f} m)")
        print(f"精度提升: {improvement:.2f}%")
        
        if smoothness_results and len(smoothness_results) >= 2:
            jerk_rms = [r['jerk_rms'] for r in smoothness_results]
            best_smooth_idx = np.argmin(jerk_rms)
            jerk_improvement = (max(jerk_rms) - min(jerk_rms)) / max(jerk_rms) * 100
            print(f"最平滑: {labels[best_smooth_idx]} (Jerk RMS = {jerk_rms[best_smooth_idx]:.4f} m/s³)")
            print(f"平滑度提升: {jerk_improvement:.2f}%")
    
    print("="*70)


def main():
    parser = argparse.ArgumentParser(description='轨迹对比与评测脚本')
    parser.add_argument('--trajectories', '-t', nargs='+', required=True,
                        help='轨迹文件路径列表 (TUM 格式)')
    parser.add_argument('--labels', '-l', nargs='+', default=None,
                        help='轨迹标签列表')
    parser.add_argument('--gt', '-g', type=str, default=None,
                        help='Ground Truth 文件路径')
    parser.add_argument('--output', '-o', type=str, default='.',
                        help='输出目录')
    parser.add_argument('--align', action='store_true',
                        help='对齐轨迹到 GT (SE3)')
    parser.add_argument('--no-time-align', action='store_true',
                        help='不按时间对齐（用于关键点对比）')
    parser.add_argument('--progress-align', action='store_true',
                        help='按路径进度对齐（保证起点对起点、终点对终点）')
    parser.add_argument('--nearest-neighbor', '--nn', action='store_true',
                        help='最近邻匹配（推荐：起点对齐后，每个轨迹点匹配GT中最近的点）')
    parser.add_argument('--num-points', '-n', type=int, default=None,
                        help='路径进度对齐时的目标点数（默认取较小值）')
    parser.add_argument('--downsample', '-d', type=float, default=None,
                        help='统一下采样到指定频率 (Hz)，如 10.0')
    
    args = parser.parse_args()
    
    # 加载轨迹
    trajectories = []
    for traj_path in args.trajectories:
        if not os.path.exists(traj_path):
            print(f"错误: 文件不存在 - {traj_path}")
            return
        traj = load_tum_trajectory(traj_path)
        print(f"加载轨迹: {traj_path} ({len(traj)} points)")
        
        # 统一下采样
        if args.downsample:
            traj = downsample_trajectory(traj, args.downsample)
        
        trajectories.append(traj)
    
    # 设置标签
    if args.labels:
        labels = args.labels
    else:
        labels = [os.path.basename(p).replace('.txt', '') for p in args.trajectories]
    
    # 加载 GT
    gt = None
    if args.gt:
        if not os.path.exists(args.gt):
            print(f"错误: GT 文件不存在 - {args.gt}")
            return
        gt = load_tum_trajectory(args.gt)
        print(f"加载 Ground Truth: {args.gt} ({len(gt)} points)")
    
    # 确保输出目录存在
    os.makedirs(args.output, exist_ok=True)
    
    # 如果有 GT，计算误差
    ate_results = []
    rpe_results = []
    aligned_trajectories = []
    
    if gt is not None:
        for i, traj in enumerate(trajectories):
            print(f"\n处理轨迹 [{labels[i]}]:")
            
            # 选择对齐方式
            if args.nearest_neighbor:
                # 最近邻匹配（推荐）
                aligned_traj, aligned_gt = align_by_nearest_neighbor(traj, gt, initial_align=True)
            elif args.progress_align:
                # 按路径进度对齐
                aligned_traj, aligned_gt = align_by_path_progress(traj, gt, args.num_points)
            elif not args.no_time_align:
                # 按时间戳对齐
                aligned_traj, aligned_gt = align_trajectories_by_time(traj, gt)
            else:
                # 直接按索引对齐（不推荐）
                min_len = min(len(traj), len(gt))
                aligned_traj, aligned_gt = traj[:min_len], gt[:min_len]
                print(f"  索引对齐: 取前 {min_len} 点")
            
            # SE3 对齐（可选，最近邻匹配时不需要）
            if args.align and not args.nearest_neighbor:
                aligned_traj = align_trajectory_to_gt(aligned_traj, aligned_gt)
            
            aligned_trajectories.append(aligned_traj)
            
            # 计算 ATE 和 RPE
            ate = compute_ate(aligned_traj, aligned_gt)
            rpe = compute_rpe(aligned_traj, aligned_gt)
            
            ate_results.append(ate)
            rpe_results.append(rpe)
        
        # 计算每个轨迹的平滑度（统一下采样到 10Hz 再计算，确保公平）
        smoothness_results = []
        print("\n计算轨迹平滑度（统一 10Hz）:")
        for i, traj in enumerate(trajectories):
            # 先下采样到 10Hz
            traj_10hz = downsample_trajectory(traj, target_hz=10.0)
            sm = compute_smoothness(traj_10hz)
            smoothness_results.append(sm)
        
        # 打印统计
        print_statistics(ate_results, rpe_results, labels, smoothness_results)
        
        # 绘制误差曲线
        plot_error_curves(
            ate_results, labels,
            os.path.join(args.output, 'error_curves.png')
        )
        
        # 使用完整轨迹绘图（而非截断后的对齐轨迹）
        plot_trajectories_2d(
            trajectories, labels, gt,
            os.path.join(args.output, 'trajectory_comparison.png')
        )
    else:
        # 没有 GT，只绘制轨迹对比
        plot_trajectories_2d(
            trajectories, labels, None,
            os.path.join(args.output, 'trajectory_comparison.png')
        )
        print("提示: 未提供 GT 文件，仅生成轨迹对比图")


if __name__ == '__main__':
    main()
