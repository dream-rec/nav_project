# 轨迹评测工具使用说明

## 概述

本工具用于对比 EKF 融合版本与非 EKF 版本的轨迹定位精度。

- **无 EKF**: FastLIVO2 里程计，话题 `/Odometry`，10Hz
- **带 EKF**: FastLIVO2 + T265 融合，话题 `/odometry/filtered`，50Hz

---

## 工具列表

| 文件 | 说明 |
|------|------|
| `trajectory_recorder.py` | ROS 2 轨迹记录节点 |
| `trajectory_compare.py` | 轨迹对比与评测脚本 |
| `ground_truth_l_shape.txt` | L 型轨迹 GT 模板 |

---

## 完整评测流程

### 步骤 1: 准备 Ground Truth

编辑 `ground_truth_l_shape.txt`，填入实测的 L 型轨迹关键点坐标。

### 步骤 2: 同时记录两种轨迹（推荐）

```bash
# 终端 1: 启动导航系统 (带 EKF 模式)
cd /home/jetson/workspace/PB_RMSimulation
# 修改 real_nav.sh 中 user_ekf:=True
./real_nav.sh

# 终端 2: 同时记录两个话题
cd /home/jetson/workspace/PB_RMSimulation/trajectory_tools
python3 trajectory_recorder.py --both -o test1

# 遥控机器人沿 L 型轨迹行走
# 完成后按 Ctrl+C 停止记录
# 生成文件: test1_Odometry.txt, test1_odometry_filtered.txt
```

### 步骤 3: 对比分析（统一下采样到 10Hz）

```bash
python3 trajectory_compare.py \
  -t test1_Odometry.txt test1_odometry_filtered.txt \
  -l "无EKF(10Hz)" "带EKF(50Hz)" \
  -g ground_truth_l_shape.txt \
  --downsample 10.0 \
  -o ./results
```

---

## 命令参数说明

### trajectory_recorder.py

| 参数 | 说明 |
|------|------|
| `--both` | **同时记录** `/Odometry` 和 `/odometry/filtered` |
| `--topics <t1> <t2>` | 自定义多个话题 |
| `--ekf` | 仅记录 `/odometry/filtered` |
| `--no-ekf` | 仅记录 `/Odometry` |
| `-o <prefix>` | 输出文件前缀 |

### trajectory_compare.py

| 参数 | 说明 |
|------|------|
| `-t <files...>` | 轨迹文件列表 |
| `-l <labels...>` | 轨迹标签列表 |
| `-g <file>` | Ground Truth 文件 |
| `-o <dir>` | 输出目录 |
| `-d <hz>` / `--downsample` | **统一下采样到指定频率** (如 10.0) |
| `--align` | SE3 对齐轨迹到 GT |
| `--no-time-align` | 不按时间对齐（关键点对比） |

---

## 输出说明

### 生成文件

- `trajectory_comparison.png` - 2D 轨迹俯视图对比
- `error_curves.png` - 误差曲线与统计柱状图

### 误差指标

| 指标 | 说明 |
|------|------|
| **ATE RMSE** | 绝对轨迹误差均方根，越小越好 |
| **ATE Mean** | 平均位置误差 |
| **RPE Trans** | 相对平移误差 |
| **RPE Rot** | 相对旋转误差 (度) |

---

## 注意事项

1. 使用 `--both` 可确保两种模式在**完全相同的时间段**内记录
2. 使用 `--downsample 10.0` 统一下采样到 10Hz，确保对比公平
3. 确保起始位置与 GT 起点对齐
4. 建议每条轨迹重复记录 3+ 次取平均
