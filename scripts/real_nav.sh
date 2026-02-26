#!/bin/bash
# 清除所有 ROS 相关环境变量，确保干净启动
unset AMENT_PREFIX_PATH
unset CMAKE_PREFIX_PATH
unset COLCON_PREFIX_PATH
unset ROS_PACKAGE_PATH
unset LD_LIBRARY_PATH

export ROS_DOMAIN_ID=66

# 只 source ROS2 基础环境
source /opt/ros/humble/setup.bash

# 加载 Nav2
source /home/jetson/workspace/nav2_ws/install/local_setup.bash

# 加载 PB_RMSimulation（最后加载，优先级最高）
source /home/jetson/workspace/PB_RMSimulation/install/local_setup.bash

# 强制将 PB_RMSimulation 的库路径放在最前面
export LD_LIBRARY_PATH="/home/jetson/workspace/PB_RMSimulation/install/vikit_ros/lib:/home/jetson/workspace/PB_RMSimulation/install/vikit_common/lib:/home/jetson/workspace/PB_RMSimulation/install/fast_livo/lib:$LD_LIBRARY_PATH"

# 验证使用的是 PB_RMSimulation 中的 fast_livo
echo "Using fast_livo from: $(ros2 pkg prefix fast_livo)" 

============ 清理函数 ============
cleanup_ros_nodes() {
    echo ""
    echo "======================================"
    echo "正在清理 ROS 2 节点..."
    echo "======================================"
    
    # ---- 来自 bringup_real.launch.py 的所有节点 ----
    # LIO 相关
    pkill -9 -f "fastlivo_mapping" 2>/dev/null
    pkill -9 -f "fastlio_mapping" 2>/dev/null
    pkill -9 -f "pointlio_mapping" 2>/dev/null
    pkill -9 -f "laserMapping" 2>/dev/null
    
    # 传感器驱动
    pkill -9 -f "livox_ros_driver2_node" 2>/dev/null
    pkill -9 -f "livox_lidar_publisher" 2>/dev/null
    pkill -9 -f "usb_cam_flip_node" 2>/dev/null
    pkill -9 -f "t265" 2>/dev/null
    pkill -9 -f "realsense" 2>/dev/null
    
    # 点云处理
    pkill -9 -f "ground_segmentation_node" 2>/dev/null
    pkill -9 -f "pointcloud_to_laserscan" 2>/dev/null
    pkill -9 -f "complementary_filter" 2>/dev/null
    
    # 定位相关
    pkill -9 -f "icp_registration" 2>/dev/null
    pkill -9 -f "slam_toolbox" 2>/dev/null
    pkill -9 -f "amcl" 2>/dev/null
    pkill -9 -f "map_server" 2>/dev/null
    pkill -9 -f "initialpose_to_tf" 2>/dev/null
    
    # EKF 融合
    pkill -9 -f "ekf_fusion_node" 2>/dev/null
    pkill -9 -f "user_ekf" 2>/dev/null
    
    # Nav2 相关
    pkill -9 -f "component_container" 2>/dev/null
    pkill -9 -f "bt_navigator" 2>/dev/null
    pkill -9 -f "controller_server" 2>/dev/null
    pkill -9 -f "planner_server" 2>/dev/null
    pkill -9 -f "behavior_server" 2>/dev/null
    pkill -9 -f "lifecycle_manager" 2>/dev/null
    
    # TF 和通用节点
    pkill -9 -f "robot_state_publisher" 2>/dev/null
    pkill -9 -f "static_transform_publisher" 2>/dev/null
    pkill -9 -f "rviz2" 2>/dev/null
    
    # 等待进程完全退出
    sleep 2
    
    # 清理 ROS 2 daemon
    ros2 daemon stop 2>/dev/null
    sleep 0.5
    ros2 daemon start 2>/dev/null
    
    echo "清理完成"
}

# # 捕获 Ctrl+C 和脚本退出信号
trap cleanup_ros_nodes EXIT INT TERM

# # ============ 启动前清理 ============
# echo "启动前清理残留节点..."
# cleanup_ros_nodes
# echo ""

# 日志文件路径
LOG_FILE="/tmp/real_nav_$(date +%Y%m%d_%H%M%S).log"
echo "日志输出到: $LOG_FILE"

# taskset -c 0-8 ros2 launch rm_nav_bringup bringup_real.launch.py world:=DEBUG mode:=mapping lio:=pointlio lio_rviz:=True nav_rviz:=False

# ros2 launch rm_nav_bringup bringup_real.launch.py world:=20151107_scanner mode:=nav lio:=fastlio localization:=amcl lio_rviz:=False nav_rviz:=True
taskset -c 0-8 ros2 launch rm_nav_bringup bringup_real.launch.py world:=floor1_yaw0 mode:=nav lio:=fastlivo2 localization:=icp lio_rviz:=False nav_rviz:=True use_sim_time:=False user_ekf:=True lio_rviz:=False nav_rviz:=True 2>&1 | tee "$LOG_FILE"

# mapping
# taskset -c 0-8 ros2 launch rm_nav_bringup bringup_real.launch.py world:=DEBUG mode:=mapping lio:=fastlivo2 lio_rviz:=False nav_rviz:=True use_sim_time:=False user_ekf:=False lio_rviz:=False nav_rviz:=True


# taskset -c 0-8 ros2 launch rm_nav_bringup bringup_real.launch.py world:=20251111_scanner mode:=nav lio:=fastlio localization:=amcl lio_rviz:=False nav_rviz:=True use_sim_time:=False


# ros2 launch rm_nav_bri ngup bringup_real.launch.py \
# world:=YOUR_WORLD_NAME \
# mode:=nav \
# lio:=fastlio \
# localization:=slam_toolbox \
# lio_rviz:=False \
# nav_rviz:=True


# ros2 launch rm_nav_bringup bringup_sim.launch.py world:=20151107_scanner mode:=nav lio:=fastlio localization:=amcl lio_rviz:=False nav_rviz:=True