## 说明文档

**代码路径：** `/home/jetson/workspace/PB_RMSimulation` 当前G1导航主仓库。仓库包含完整闭环流程代码：底层传感器驱动、FAST-LIVO2 主里程计、ICP 全局定位、Nav2 规划控制、跨楼层切图、T265+LIVO2 的 EKF 融合、语音交互调度，以及配套的轨迹评测和标定工具。实际运行中，导航主入口是 `real_nav.sh`，核心编排在 `src/rm_nav_bringup/launch/bringup_real.launch.py`。


### 启动流程

启动脚本路径为 `/home/jetson/workspace/PB_RMSimulation/real_nav.sh`

``` bash
# 一键启动nav2脚本
cd /home/jetson/workspace/PB_RMSimulation
./real_nav.sh      # 可调整参数，注册参数说明在bringup_real.launch.py

# 语音交互
python3 audio.py

# 运动控制
./sport.sh

# 可选，测试用
python3 test_audio.py # 测试发送cmd命令到固定话题，可模仿语音指令
```


### 核心节点目录
```text
src/
├── rm_driver/                  # 硬件驱动层
│   ├── livox_ros_driver2/      # Mid360 雷达驱动
│   ├── t265_driver/            # T265 驱动
│   ├── realsense2_camera_msgs/ # Realsense 消息定义
│   └── image_flip/             # 相机图像翻转节点
│
├── rm_localization/            # 定位与里程计层
│   ├── FAST_LIVO2/             # 主里程计（当前实车主用）
│   ├── icp_registration/       # 全局定位（map->odom）
│   ├── point_lio/              # 备选里程计
│   ├── rpg_vikit/              # FAST_LIVO2 依赖
│   └── sophus/                 # FAST_LIVO2 依赖
│
├── rm_nav_bringup/             # 总装启动层（实车/仿真）
│   ├── launch/bringup_real.launch.py
│   ├── config/reality/*.yaml
│   ├── config/simulation/*.yaml
│   ├── config/user_ekf/*.yaml
│   ├── map/*.yaml|*.pgm|*.posegraph
│   ├── PCD/*.pcd
│   └── scripts/initialpose_to_tf.py
│
├── rm_navigation/              # Nav2 相关包
│   ├── rm_navigation/launch/   # map_server / nav2 / amcl 等
│   ├── fake_vel_transform/
│   ├── teb_local_planner/
│   └── costmap_converter/
│
├── rm_switch/                  # 切图/楼层切换节点（map_switch）
│   ├── src/map_switch.cpp
│   └── config/map_switch.yaml
│
├── rm_user_ekf/                # EKF 融合（T265 + 主里程计）
│   └── rm_user_ekf/ekf_fusion_node.py
│
├── rm_perception/              # 感知预处理
│   ├── linefit_ground_segementation_ros2/
│   ├── pointcloud_to_laserscan/
│   └── imu_complementary_filter/
│
└── rm_simulation/              # 仿真相关
	├── pb_rm_simulation/
	└── livox_laser_simulation_RO2/
```

### EKF融合
路径：`/home/jetson/workspace/PB_RMSimulation/src/rm_user_ekf`

该模块核心代码在 `src/rm_user_ekf/rm_user_ekf/ekf_fusion_node.py`，主节点为 `FusionNode`。它订阅 T265 里程计（`/camera/pose/sample`）和参考里程计（`/Odometry`），先进行一段时间数据采集与对齐初始化（含 Umeyama 对齐、激励检查、尺度与偏航修正），初始化完成后按目标频率执行 EKF 预测/更新，最终发布融合结果 `/odometry/filtered` 给 Nav2 使用。相关数学与工具函数在 `src/rm_user_ekf/rm_user_ekf/ekf_utils.py`，参数入口在 `src/rm_nav_bringup/config/user_ekf/user_ekf_params_real.yaml`。若需调整融合稳定性，优先改该参数文件中的 `target_freq`、`Q/R` 噪声、`min_duration` 等字段。

### 上下楼切图

路径：`/home/jetson/workspace/PB_RMSimulation/src/rm_switch`

跨楼层切图主代码在 `src/rm_switch/src/map_switch.cpp`，参数在 `src/rm_switch/config/map_switch.yaml`。节点监听 `/agent/switch`，触发后会调用 `/map_server/load_map` 切换二维地图，清理全局/局部 costmap，再发布 `/map_switch/pcd_path` 通知 ICP 切换对应 PCD，并发布 `/initialpose` 做重定位。ICP 对应处理代码在 `src/rm_localization/icp_registration/src/icp_registration.cpp`（`pcdPathCallback`/`initialPoseCallback`），会在切图后进入“等待外部初始位姿”状态，避免直接用旧状态继续配准。

里程计热重载依赖 FAST-LIVO2 的电梯模式接口，代码在 `src/rm_localization/FAST_LIVO2/src/LIVMapper.cpp`：通过 `/livo2/set_elevator_mode` 暂停/恢复关键 TF 发布，通过 `/livo2/reset_pose` 重置内部状态（位置、姿态、速度、地图相关状态）。这套“切图 + 重定位 + 里程计复位”联合机制，主要用于规避电梯过程 Z 轴加速度对 Odom 的污染，已在实测中用于解决跨层瞬移、漂移累积和定位断续问题。

### 语音交互
路径：`/home/jetson/workspace/PB_RMSimulation/audio.py`
测试文件：`/home/jetson/workspace/PB_RMSimulation/test_audio.py`

语音交互主文件为 `audio.py`，承担任务编排器角色：接收语音指令，管理点到点导航状态，发布展点到站与当前位置信息，必要时触发切图、电梯模式切换和位姿重置。

`audio.py` 内的 `AudioNavigationInterface` 是 ROS2 主节点：
- 接收命令：`/agent/pubcmd`
- 发布状态：`/agent/nav_point`、`/agent/cur_position`
- 联动切图：发布 `/agent/switch`
- 联动热重载：调用 `/livo2/set_elevator_mode`，发布 `/livo2/reset_pose` 和 `/initialpose`

测试脚本 `test_audio.py` 用于手工模拟语音指令，支持交互式命令与回显监听，便于在不上语音链路时单测导航状态机。


### 运动控制
路径：`/home/jetson/workspace/PB_RMSimulation/sport.sh`
启动文件：`/home/jetson/workspace/PB_RMSimulation/sportmode_ros2.py`

`sport.sh` 本身是轻量启动脚本，实际运控逻辑在 `sportmode_ros2.py`：节点 `SportModeROS2` 订阅 `/cmd_vel`，按固定频率（默认 50Hz）发送 Unitree 运动控制命令；内部实现了速度缩放、死区过滤、命令超时刹停、遥控器 Select 紧急退出，以及机器人连接状态检查。





### 工具包
路径：`/home/jetson/workspace/PB_RMSimulation/tools`

`tools` 分为“评测、标定、地图修正”三类：

1) 轨迹评测（`tools/trajectory_tools`）
- `tools/trajectory_tools/trajectory_recorder.py`：记录 `/Odometry` 与 `/odometry/filtered`
- `tools/trajectory_tools/trajectory_compare.py`：输出轨迹对比图与误差曲线（ATE/RPE）
- `tools/trajectory_tools/README.md`：包含标准评测流程（建议统一下采样频率做公平对比）

2) 相机-雷达标定与数据预处理（`tools/calibr_ws`）
- `tools/calibr_ws/src/FAST-Calib-ROS2/`：FAST-Calib ROS2 主体
- `tools/calibr_ws/scripts/extract_images.py`：从 rosbag2 指定图像话题批量导出 png
- `tools/calibr_ws/scripts/distance_filter_tool.py`：自动识别点云消息类型，导出带 intensity 的 PCD，并支持交互选点生成范围文件
- `tools/calibr_ws/scripts/analyze_pcd.py`：统计点云 XYZ 范围和分位数，用于快速确认数据分布

3) 地图一致性修正（仓库根 `tools`）
- `tools/pgm_pcd_aligner.py`：PGM/PCD 交互式对齐工具，通过移动与旋转点云反推 YAML `origin`
- `tools/fix_map_yaw.py`：修复 map yaw≈π 场景，自动生成 `_yaw0` 地图与 YAML，避免 Nav2 static layer 对非零 yaw 的兼容性问题




