#!/bin/bash
export ROS_DOMAIN_ID=66

source /home/jetson/workspace/PB_RMSimulation/install/setup.bash 

ros2 launch rm_nav_bringup bringup_sim.launch.py \
  world:=rmuc_2025\
  mode:=mapping \
  lio:=pointlio \
  lio_rviz:=False \
  nav_rviz:=True \
  use_sim_time:=true \
  localization:=slam_toolbox