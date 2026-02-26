#!/bin/bash
# auto_navigate.sh - 完整的导航流程
export ROS_DOMAIN_ID=66

echo "🤖 开始自动导航流程..."

# 参数设置
INIT_X=${1:-0.0}
INIT_Y=${2:-0.0}
GOAL_X=${3:-17.77}
GOAL_Y=${4:-2.44}

echo "📍 初始位姿: ($INIT_X, $INIT_Y)"
echo "🎯 目标位置: ($GOAL_X, $GOAL_Y)"

# 步骤1: 设置初始位姿
echo "📝 步骤1: 设置初始位姿..."
ros2 topic pub /initialpose geometry_msgs/PoseWithCovarianceStamped "
header:
  stamp: {sec: 0, nanosec: 0}
  frame_id: 'map'
pose:
  pose:
    position: {x: $INIT_X, y: $INIT_Y, z: 0.0}
    orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
  covariance: [0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.06853891945200942]
" --once

echo "⏳ 等待定位稳定..."
sleep 3

# 步骤2: 发送导航目标
echo "📝 步骤2: 发送导航目标..."
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "
pose:
  header:
    stamp: {sec: 0, nanosec: 0}
    frame_id: 'map'
  pose:
    position: {x: $GOAL_X, y: $GOAL_Y, z: 0.0}
    orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
"

echo "✅ 导航流程启动完成"