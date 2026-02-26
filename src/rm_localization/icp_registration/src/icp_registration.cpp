#include "icp_registration/icp_registration.hpp"
#include <Eigen/src/Geometry/Quaternion.h>
#include <Eigen/src/Geometry/Transform.h>
#include <chrono>
#include <geometry_msgs/msg/detail/pose_with_covariance_stamped__struct.hpp>
#include <iostream>
#include <pcl/features/normal_3d.h>
#include <pcl/io/pcd_io.h>
#include <pcl/common/transforms.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/qos.hpp>
#include <stdexcept>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/create_timer_ros.h>

namespace icp {

IcpNode::IcpNode(const rclcpp::NodeOptions &options)
    : Node("icp_registration", options), rough_iter_(10), refine_iter_(5),
      first_scan_(true), wait_for_external_pose_(false) {
  is_ready_ = false;
  cloud_in_ =
      pcl::PointCloud<pcl::PointXYZI>::Ptr(new pcl::PointCloud<pcl::PointXYZI>);
  // this->declare_parameter("use_sim_time", false);
  double rough_leaf_size = this->declare_parameter("rough_leaf_size", 0.4);
  double refine_leaf_size = this->declare_parameter("refine_leaf_size", 0.1);
  voxel_rough_filter_.setLeafSize(rough_leaf_size, rough_leaf_size,
                                  rough_leaf_size);
  voxel_refine_filter_.setLeafSize(refine_leaf_size, refine_leaf_size,
                                   refine_leaf_size);

  pcd_path_ = this->declare_parameter("pcd_path", std::string(""));
  if (!std::filesystem::exists(pcd_path_)) {
    RCLCPP_ERROR(this->get_logger(), "Invalid pcd path: %s", pcd_path_.c_str());
    throw std::runtime_error("Invalid pcd path");
  }
  // Read the pcd file
  pcl::PCDReader reader;
  pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(
      new pcl::PointCloud<pcl::PointXYZI>);
  reader.read(pcd_path_, *cloud);
  voxel_refine_filter_.setInputCloud(cloud);
  voxel_refine_filter_.filter(*cloud);

  // Apply configured transform (translation + rotation) to align PCD底面与map平面
  std::vector<double> pcd_translate_vec = this->declare_parameter(
      "pcd_translation", std::vector<double>{0.0, 0.0, 0.0});
  std::vector<double> pcd_rpy_vec = this->declare_parameter(
      "pcd_rpy", std::vector<double>{0.0, 0.0, 0.0});

  try {
    pcd_tx_ = pcd_translate_vec.at(0);
    pcd_ty_ = pcd_translate_vec.at(1);
    pcd_tz_ = pcd_translate_vec.at(2);
    pcd_roll_ = pcd_rpy_vec.at(0);
    pcd_pitch_ = pcd_rpy_vec.at(1);
    pcd_yaw_ = pcd_rpy_vec.at(2);
  } catch (const std::out_of_range &ex) {
    RCLCPP_WARN(this->get_logger(), "pcd_translation/pcd_rpy should have 3 elements");
    pcd_tx_ = pcd_ty_ = pcd_tz_ = 0.0;
    pcd_roll_ = pcd_pitch_ = pcd_yaw_ = 0.0;
  }

  // build Eigen transform
  Eigen::Affine3d tf = Eigen::Affine3d::Identity();
  tf.translation() << pcd_tx_, pcd_ty_, pcd_tz_;
  tf.rotate(Eigen::AngleAxisd(pcd_yaw_, Eigen::Vector3d::UnitZ()));
  tf.rotate(Eigen::AngleAxisd(pcd_pitch_, Eigen::Vector3d::UnitY()));
  tf.rotate(Eigen::AngleAxisd(pcd_roll_, Eigen::Vector3d::UnitX()));

  pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_transformed(
      new pcl::PointCloud<pcl::PointXYZI>);
  pcl::transformPointCloud(*cloud, *cloud_transformed, tf.matrix());

  // Add normal to the pointcloud (use transformed cloud)
  refine_map_ = addNorm(cloud_transformed);
  pcl::PointCloud<pcl::PointXYZI>::Ptr point_rough(
      new pcl::PointCloud<pcl::PointXYZI>);
  pcl::PointCloud<pcl::PointXYZI>::Ptr filterd_point_rough(
      new pcl::PointCloud<pcl::PointXYZI>);
  pcl::copyPointCloud(*refine_map_, *point_rough);
  voxel_rough_filter_.setInputCloud(point_rough);
  voxel_rough_filter_.filter(*filterd_point_rough);
  rough_map_ = addNorm(filterd_point_rough);

  icp_rough_.setMaximumIterations(rough_iter_);
  icp_rough_.setInputTarget(rough_map_);

  icp_refine_.setMaximumIterations(refine_iter_);
  icp_refine_.setInputTarget(refine_map_);

  RCLCPP_INFO(this->get_logger(), "pcd point size: %ld, %ld",
              refine_map_->size(), rough_map_->size());

  // Parameters - 必须在使用 map_frame_id_ 之前声明
  map_frame_id_ = this->declare_parameter("map_frame_id", std::string("map"));
  odom_frame_id_ =
      this->declare_parameter("odom_frame_id", std::string("odom"));
  range_odom_frame_id_ =
      this->declare_parameter("range_odom_frame_id", std::string("lidar_odom"));
  laser_frame_id_ =
      this->declare_parameter("laser_frame_id", std::string("laser"));

  // 发布加载的PCD点云用于RViz2可视化
  map_cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/icp_map_cloud", rclcpp::QoS(1).transient_local().reliable());
  
  // 发布 ICP 就绪状态
  ready_status_pub_ = this->create_publisher<std_msgs::msg::Bool>(
      "/icp/ready", rclcpp::QoS(1).transient_local().reliable());

  // Convert transformed cloud to ROS message for publishing
  pcl::toROSMsg(*cloud_transformed, map_cloud_msg_);
  map_cloud_msg_.header.frame_id = map_frame_id_;

  // 定时发布点云 (1Hz)
  map_cloud_timer_ = this->create_wall_timer(
      std::chrono::seconds(1),
      [this]() {
        map_cloud_msg_.header.stamp = this->now();
        map_cloud_pub_->publish(map_cloud_msg_);
      });

  RCLCPP_INFO(this->get_logger(), "Publishing transformed PCD map on /icp_map_cloud topic");
  thresh_ = this->declare_parameter("thresh", 0.15);
  xy_offset_ = this->declare_parameter("xy_offset", 0.2);
  yaw_offset_ = this->declare_parameter("yaw_offset", 30.0) * M_PI / 180.0;
  yaw_resolution_ =
      this->declare_parameter("yaw_resolution", 10.0) * M_PI / 180.0;
  std::vector<double> initial_pose_vec = this->declare_parameter(
      "initial_pose", std::vector<double>{0, 0, 0, 0, 0, 0});
  try {
    initial_pose_.position.x = initial_pose_vec.at(0);
    initial_pose_.position.y = initial_pose_vec.at(1);
    initial_pose_.position.z = initial_pose_vec.at(2);
    tf2::Quaternion q;
    q.setRPY(initial_pose_vec.at(3), initial_pose_vec.at(4),
             initial_pose_vec.at(5));
    initial_pose_.orientation.w = q.w();
    initial_pose_.orientation.x = q.x();
    initial_pose_.orientation.y = q.y();
    initial_pose_.orientation.z = q.z();
  } catch (const std::out_of_range &ex) {
    RCLCPP_ERROR(this->get_logger(),
                 "initial_pose is not a vector with 6 elements, what():%s",
                 ex.what());
  }

  // Set up the pointcloud subscriber
  std::string pointcloud_topic = this->declare_parameter(
      "pointcloud_topic", std::string("/livox/lidar/pointcloud"));
  RCLCPP_INFO(this->get_logger(), "pointcloud_topic: %s",
              pointcloud_topic.c_str());
  auto qos = rclcpp::QoS(rclcpp::KeepLast(10));
  pointcloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      pointcloud_topic, qos,
      std::bind(&IcpNode::pointcloudCallback, this, std::placeholders::_1));
  // Set up the initial pose subscriber
  initial_pose_sub_ =
      create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
          "/initialpose", qos,
          [this](geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
            initialPoseCallback(msg);
          });
  
  // 订阅 PCD 路径切换话题
  pcd_path_sub_ = create_subscription<std_msgs::msg::String>(
      "/map_switch/pcd_path", 
      rclcpp::QoS(1).transient_local().reliable(),
      [this](std_msgs::msg::String::SharedPtr msg) {
        pcdPathCallback(msg);
      });

  // Set up the transform broadcaster
  tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  auto timer_interface = std::make_shared<tf2_ros::CreateTimerROS>(
      this->get_node_base_interface(), this->get_node_timers_interface());
  tf_buffer_->setCreateTimerInterface(timer_interface);
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  // Set up the timer
  // timer_ = create_wall_timer(std::chrono::milliseconds(10), [this]() {
  //   if (is_ready_) {
  //     map_to_odom_.header.stamp = now();
  //     map_to_odom_.header.frame_id = map_frame_id_;
  //     map_to_odom_.child_frame_id = odom_frame_id_;
  //     tf_broadcaster_->sendTransform(map_to_odom_);
  //   }
  // });

  tf_publisher_thread_ = std::make_unique<std::thread>([this]() {
    rclcpp::Rate rate(100);
    while (rclcpp::ok()) {
      {
        std::lock_guard lock(mutex_);
        if (is_ready_) {
            RCLCPP_DEBUG_STREAM(this->get_logger(),
                     "Publishing tf"
                       << map_to_odom_.transform.translation.x << " "
                       << map_to_odom_.transform.translation.y << " "
                       << map_to_odom_.transform.translation.z);
          map_to_odom_.header.stamp = now();
          map_to_odom_.header.frame_id = map_frame_id_;
          map_to_odom_.child_frame_id = odom_frame_id_;
          tf_broadcaster_->sendTransform(map_to_odom_);
        }
      }
      rate.sleep();
    }
  });

  // 定时ICP参数
  periodic_icp_enabled_ = this->declare_parameter("periodic_icp_enabled", false);
  periodic_icp_interval_ = this->declare_parameter("periodic_icp_interval", 100);
  frame_count_ = 0;
  reset_cooldown_ = 0;
  
  // 安全阈值参数 - 防止ICP瞬移
  max_translation_correction_ = this->declare_parameter("max_translation_correction", 0.5);  // 默认0.5米
  max_rotation_correction_ = this->declare_parameter("max_rotation_correction", 15.0) * M_PI / 180.0;  // 默认15度，转为弧度

  if (periodic_icp_enabled_) {
    RCLCPP_INFO(this->get_logger(), "Periodic ICP enabled, interval: %d frames, max_trans: %.2fm, max_rot: %.1fdeg", 
                periodic_icp_interval_, max_translation_correction_, max_rotation_correction_ * 180.0 / M_PI);
  }

  RCLCPP_INFO(this->get_logger(), "icp_registration initialized");
}

IcpNode::~IcpNode() {
  if (tf_publisher_thread_->joinable()) {
    tf_publisher_thread_->join();
  }
}

void IcpNode::loadPcdMap(const std::string &pcd_path) {
  RCLCPP_INFO(this->get_logger(), "Loading PCD map: %s", pcd_path.c_str());
  
  if (!std::filesystem::exists(pcd_path)) {
    RCLCPP_ERROR(this->get_logger(), "PCD file not found: %s", pcd_path.c_str());
    return;
  }

  // Read the pcd file
  pcl::PCDReader reader;
  pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(
      new pcl::PointCloud<pcl::PointXYZI>);
  if (reader.read(pcd_path, *cloud) < 0) {
    RCLCPP_ERROR(this->get_logger(), "Failed to read PCD: %s", pcd_path.c_str());
    return;
  }

  voxel_refine_filter_.setInputCloud(cloud);
  voxel_refine_filter_.filter(*cloud);

  // Apply configured transform
  Eigen::Affine3d tf = Eigen::Affine3d::Identity();
  tf.translation() << pcd_tx_, pcd_ty_, pcd_tz_;
  tf.rotate(Eigen::AngleAxisd(pcd_yaw_, Eigen::Vector3d::UnitZ()));
  tf.rotate(Eigen::AngleAxisd(pcd_pitch_, Eigen::Vector3d::UnitY()));
  tf.rotate(Eigen::AngleAxisd(pcd_roll_, Eigen::Vector3d::UnitX()));

  pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_transformed(
      new pcl::PointCloud<pcl::PointXYZI>);
  pcl::transformPointCloud(*cloud, *cloud_transformed, tf.matrix());

  // Update ICP target maps
  {
    std::lock_guard lock(mutex_);
    refine_map_ = addNorm(cloud_transformed);
    pcl::PointCloud<pcl::PointXYZI>::Ptr point_rough(
        new pcl::PointCloud<pcl::PointXYZI>);
    pcl::PointCloud<pcl::PointXYZI>::Ptr filtered_point_rough(
        new pcl::PointCloud<pcl::PointXYZI>);
    pcl::copyPointCloud(*refine_map_, *point_rough);
    voxel_rough_filter_.setInputCloud(point_rough);
    voxel_rough_filter_.filter(*filtered_point_rough);
    rough_map_ = addNorm(filtered_point_rough);

    icp_rough_.setInputTarget(rough_map_);
    icp_refine_.setInputTarget(refine_map_);

    // Update visualization message
    pcl::toROSMsg(*cloud_transformed, map_cloud_msg_);
    map_cloud_msg_.header.frame_id = map_frame_id_;
    map_cloud_msg_.header.stamp = this->now();
    map_cloud_pub_->publish(map_cloud_msg_);
  }

  pcd_path_ = pcd_path;
  RCLCPP_INFO(this->get_logger(), "PCD map loaded: %ld points (refine), %ld points (rough)",
              refine_map_->size(), rough_map_->size());
}

void IcpNode::pcdPathCallback(const std_msgs::msg::String::SharedPtr msg) {
  if (msg->data.empty()) {
    RCLCPP_WARN(this->get_logger(), "Received empty PCD path");
    return;
  }
  
  // 如果路径与当前相同，跳过
  if (msg->data == pcd_path_.string()) {
    RCLCPP_DEBUG(this->get_logger(), "Same PCD path, skipping reload");
    return;
  }
  
  RCLCPP_WARN(this->get_logger(), "Switching PCD map: %s -> %s", 
              pcd_path_.c_str(), msg->data.c_str());
  
  loadPcdMap(msg->data);
  
  // 重置状态，等待外部 /initialpose 触发 ICP 对齐（而非使用默认 initial_pose）
  // 重置状态，等待外部 /initialpose 触发 ICP 对齐（而非使用默认 initial_pose）
  is_ready_ = false;
  auto status_msg = std_msgs::msg::Bool();
  status_msg.data = false;
  ready_status_pub_->publish(status_msg);
  first_scan_ = true;
  wait_for_external_pose_ = true;  // 关键：阻止 pointcloudCallback 使用默认位姿
  RCLCPP_INFO(this->get_logger(), "地图切换：等待 /initialpose 重新初始化 ICP");
}

void IcpNode::pointcloudCallback(
    const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
  pcl::fromROSMsg(*msg, *cloud_in_);
  // 首次扫描时自动初始化（但地图切换场景需等待外部 /initialpose）
  if (first_scan_ && !wait_for_external_pose_) {
    auto pose_msg =
        std::make_shared<geometry_msgs::msg::PoseWithCovarianceStamped>();
    pose_msg->header = msg->header;
    pose_msg->pose.pose = initial_pose_;
    initialPoseCallback(pose_msg);
    if (is_ready_) {
      first_scan_ = false;
      RCLCPP_INFO(this->get_logger(), "首次扫描初始化完成");
    }
  }

  // 如果首次初始化未完成，每隔一段时间重试
  if (!is_ready_ && !first_scan_) {
    static int retry_count = 0;
    retry_count++;
    // 每50帧（约5秒）重试一次初始化
    if (retry_count >= 50) {
      retry_count = 0;
      RCLCPP_WARN(this->get_logger(), "Retrying ICP initialization...");
      auto pose_msg =
          std::make_shared<geometry_msgs::msg::PoseWithCovarianceStamped>();
      pose_msg->header = msg->header;
      pose_msg->pose.pose = initial_pose_;
      initialPoseCallback(pose_msg);
    }
  }

  // 定时ICP：每隔一定帧数执行一次ICP来修正累计误差
  if (periodic_icp_enabled_ && is_ready_) {
    if (reset_cooldown_ > 0) {
        reset_cooldown_--;
        // 冷却期间不执行 periodic ICP，保持当前 TF
        return; 
    }

    frame_count_++;
    if (frame_count_ >= periodic_icp_interval_) {
      frame_count_ = 0;
      performPeriodicIcp();
    }
  }
}

void IcpNode::performPeriodicIcp() {
  if (cloud_in_->empty()) {
    RCLCPP_WARN(this->get_logger(), "Periodic ICP: empty cloud");
    return;
  }

  // 获取当前 odom->laser 变换 (lidar_odom -> livox_frame)
  Eigen::Matrix4d odom_to_laser = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d current_map_to_odom = Eigen::Matrix4d::Identity();
  
  try {
    auto transform = tf_buffer_->lookupTransform(
        odom_frame_id_, laser_frame_id_, rclcpp::Time(0),
        rclcpp::Duration::from_seconds(0.5));
    Eigen::Vector3d t(transform.transform.translation.x,
                      transform.transform.translation.y,
                      transform.transform.translation.z);
    Eigen::Quaterniond q(transform.transform.rotation.w,
                         transform.transform.rotation.x,
                         transform.transform.rotation.y,
                         transform.transform.rotation.z);
    odom_to_laser.block<3, 3>(0, 0) = q.toRotationMatrix();
    odom_to_laser.block<3, 1>(0, 3) = t;
  } catch (tf2::TransformException &ex) {
    RCLCPP_WARN(this->get_logger(), "Periodic ICP: cannot get %s->%s tf: %s", 
                odom_frame_id_.c_str(), laser_frame_id_.c_str(), ex.what());
    return;
  }

  // 获取当前 map->odom 变换
  {
    std::lock_guard lock(mutex_);
    current_map_to_odom(0, 3) = map_to_odom_.transform.translation.x;
    current_map_to_odom(1, 3) = map_to_odom_.transform.translation.y;
    current_map_to_odom(2, 3) = map_to_odom_.transform.translation.z;
    Eigen::Quaterniond q(map_to_odom_.transform.rotation.w,
                         map_to_odom_.transform.rotation.x,
                         map_to_odom_.transform.rotation.y,
                         map_to_odom_.transform.rotation.z);
    current_map_to_odom.block<3, 3>(0, 0) = q.toRotationMatrix();
  }

  // 计算当前 map->laser 作为ICP初始猜测
  Eigen::Matrix4d init_guess = current_map_to_odom * odom_to_laser;

  // 执行ICP配准
  RCLCPP_DEBUG(this->get_logger(), "Periodic ICP: aligning...");
  auto tic = std::chrono::steady_clock::now();
  Eigen::Matrix4d map_to_laser = multiAlignSync(cloud_in_, init_guess);
  auto toc = std::chrono::steady_clock::now();
  double elapsed_ms = std::chrono::duration<double, std::milli>(toc - tic).count();
  
  if (!success_) {
    RCLCPP_WARN(this->get_logger(), "Periodic ICP failed (%.1f ms), keeping previous pose", elapsed_ms);
    return;
  }

  // 计算 laser->odom = (odom->laser)^(-1)
  Eigen::Matrix4d laser_to_odom = odom_to_laser.inverse();

  // 计算新的 map->odom = map->laser * laser->odom
  Eigen::Matrix4d result = map_to_laser * laser_to_odom;
  Eigen::Quaterniond q_result(result.block<3, 3>(0, 0));
  q_result.normalize();

  // 计算修正量，用于安全检查和日志
  Eigen::Vector3d delta_pos = result.block<3,1>(0,3) - current_map_to_odom.block<3,1>(0,3);
  double delta_dist = delta_pos.norm();
  
  // 计算旋转差异 (使用四元数角度差)
  Eigen::Quaterniond q_current(current_map_to_odom.block<3,3>(0,0));
  double delta_angle = q_current.angularDistance(q_result);
  
  // 安全阈值熔断检查 - 防止电梯等退化环境导致瞬移
  if (delta_dist > max_translation_correction_) {
    RCLCPP_WARN(this->get_logger(), 
        "[ICP熔断] 平移修正过大 (%.3fm > %.3fm)，丢弃本次ICP结果，防止瞬移", 
        delta_dist, max_translation_correction_);
    return;
  }
  if (delta_angle > max_rotation_correction_) {
    RCLCPP_WARN(this->get_logger(), 
        "[ICP熔断] 旋转修正过大 (%.1fdeg > %.1fdeg)，丢弃本次ICP结果，防止瞬移", 
        delta_angle * 180.0 / M_PI, max_rotation_correction_ * 180.0 / M_PI);
    return;
  }
  
  {
    std::lock_guard lock(mutex_);
    map_to_odom_.transform.translation.x = result(0, 3);
    map_to_odom_.transform.translation.y = result(1, 3);
    map_to_odom_.transform.translation.z = result(2, 3);
    map_to_odom_.transform.rotation.w = q_result.w();
    map_to_odom_.transform.rotation.x = q_result.x();
    map_to_odom_.transform.rotation.y = q_result.y();
    map_to_odom_.transform.rotation.z = q_result.z();
  }

  RCLCPP_INFO(this->get_logger(), "Periodic ICP: score=%.4f, delta=[%.3fm, %.1fdeg], time=%.1fms", 
              score_, delta_dist, delta_angle * 180.0 / M_PI, elapsed_ms);
}

void IcpNode::initialPoseCallback(
    const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {

  // Set the initial pose
  Eigen::Vector3d pos(msg->pose.pose.position.x, msg->pose.pose.position.y,
                      msg->pose.pose.position.z);
  Eigen::Quaterniond q(
      msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
      msg->pose.pose.orientation.y, msg->pose.pose.orientation.z);
  Eigen::Matrix4d initial_guess;
  initial_guess.block<3, 3>(0, 0) = q.toRotationMatrix();
  initial_guess.block<3, 1>(0, 3) = pos;
  initial_guess(3, 3) = 1;

  // 首先检查点云是否有效
  if (cloud_in_->empty()) {
    RCLCPP_WARN(this->get_logger(), "Waiting for valid pointcloud data...");
    return;
  }

  // 先检查TF是否可用，如果不可用则不进行ICP对齐，等待下次回调
  Eigen::Matrix4d laser_to_odom = Eigen::Matrix4d::Identity();
  try {
    // Get odom to laser transform - 使用较短的超时时间
    auto transform =
        tf_buffer_->lookupTransform(laser_frame_id_, range_odom_frame_id_, rclcpp::Time(0),
                                    rclcpp::Duration::from_seconds(1.0));
    Eigen::Vector3d t(transform.transform.translation.x,
                      transform.transform.translation.y,
                      transform.transform.translation.z);
    Eigen::Quaterniond q_tf(
        transform.transform.rotation.w, transform.transform.rotation.x,
        transform.transform.rotation.y, transform.transform.rotation.z);
    laser_to_odom.block<3, 3>(0, 0) = q_tf.toRotationMatrix();
    laser_to_odom.block<3, 1>(0, 3) = t;
  } catch (tf2::TransformException &ex) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                         "Waiting for TF %s -> %s: %s", 
                         laser_frame_id_.c_str(), range_odom_frame_id_.c_str(), ex.what());
    // 不设置 is_ready_ = false，让系统继续等待
    return;
  }

  // Align the pointcloud
  Eigen::Matrix4d map_to_laser;
  
  // 检查是否强制跳过对齐 (利用 covariance[0] < 0 作为标志位)
  // 当从电梯出来时，环境特征可能导致 ICP 错误匹配到旧位置，此时应强制信任 LIVO 重置的位姿
  if (msg->pose.covariance[0] < 0) {
      RCLCPP_WARN(this->get_logger(), "[ICP] 收到强制重置信号 (cov[0]<0)，跳过扫描匹配，直接使用初始猜测");
      map_to_laser = initial_guess;
      success_ = true;
      reset_cooldown_ = 50; // 冷却50帧(约5秒)，期间禁止自动校准
  } else {
      RCLCPP_INFO(this->get_logger(), "Aligning the pointcloud");
      map_to_laser = multiAlignSync(cloud_in_, initial_guess);
      // Eigen::Matrix4d result = align(cloud_in_, initial_guess);
      if (!success_) {
        map_to_laser = initial_guess;
        RCLCPP_ERROR(this->get_logger(), "ICP failed");
      }
  }

  // TF已在上面获取，laser_to_odom已经填充完成
  Eigen::Matrix4d result = map_to_laser * laser_to_odom.matrix().cast<double>();
  {
    std::lock_guard lock(mutex_);
    map_to_odom_.transform.translation.x = result(0, 3);
    map_to_odom_.transform.translation.y = result(1, 3);
    map_to_odom_.transform.translation.z = result(2, 3);

    Eigen::Matrix3d rotation = result.block<3, 3>(0, 0);
    q = Eigen::Quaterniond(rotation);

    map_to_odom_.transform.rotation.w = q.w();
    map_to_odom_.transform.rotation.x = q.x();
    map_to_odom_.transform.rotation.y = q.y();
    map_to_odom_.transform.rotation.z = q.z();
    map_to_odom_.transform.rotation.z = q.z();
    is_ready_ = true;
    auto status_msg = std_msgs::msg::Bool();
    status_msg.data = true;
    ready_status_pub_->publish(status_msg);
  }
  
  // 收到外部位姿后清除等待标志，并重置 first_scan
  if (wait_for_external_pose_) {
    wait_for_external_pose_ = false;
    first_scan_ = false;
    RCLCPP_INFO(this->get_logger(), "收到外部 /initialpose，ICP 重新初始化完成");
  } else {
    RCLCPP_INFO(this->get_logger(), "ICP 初始化成功，TF map->odom 就绪");
  }
}

// Eigen::Matrix4d IcpNode::align(PointCloudXYZI::Ptr source,
//                                const Eigen::Matrix4d &init_guess) {
//   success_ = false;
//   // Eigen::Vector3d xyz = init_guess.block<3, 1>(0, 3);

//   pcl::PointCloud<pcl::PointXYZI>::Ptr rough_source(
//       new pcl::PointCloud<pcl::PointXYZI>);
//   pcl::PointCloud<pcl::PointXYZI>::Ptr refine_source(
//       new pcl::PointCloud<pcl::PointXYZI>);

//   voxel_rough_filter_.setInputCloud(source);
//   voxel_rough_filter_.filter(*rough_source);
//   voxel_refine_filter_.setInputCloud(source);
//   voxel_refine_filter_.filter(*refine_source);

//   PointCloudXYZIN::Ptr rough_source_norm = addNorm(rough_source);
//   PointCloudXYZIN::Ptr refine_source_norm = addNorm(refine_source);
//   PointCloudXYZIN::Ptr align_point(new PointCloudXYZIN);
//   auto tic = std::chrono::system_clock::now();
//   icp_rough_.setInputSource(rough_source_norm);
//   icp_rough_.align(*align_point, init_guess.cast<float>());

//   score_ = icp_rough_.getFitnessScore();
//   if (!icp_rough_.hasConverged())
//     return Eigen::Matrix4d::Zero();

//   icp_refine_.setInputSource(refine_source_norm);
//   icp_refine_.align(*align_point, icp_rough_.getFinalTransformation());
//   score_ = icp_refine_.getFitnessScore();

//   if (!icp_refine_.hasConverged())
//     return Eigen::Matrix4d::Zero();
//   if (score_ > thresh_)
//     return Eigen::Matrix4d::Zero();
//   success_ = true;
//   auto toc = std::chrono::system_clock::now();
//   std::chrono::duration<double> duration = toc - tic;
//   RCLCPP_INFO(this->get_logger(), "align used: %f ms", duration.count() *
//   1000); RCLCPP_INFO(this->get_logger(), "score: %f", score_);

//   return icp_refine_.getFinalTransformation().cast<double>();
// }

Eigen::Matrix4d IcpNode::multiAlignSync(PointCloudXYZI::Ptr source,
                                        const Eigen::Matrix4d &init_guess) {
  static auto rotate2rpy = [](Eigen::Matrix3d &rot) -> Eigen::Vector3d {
    double roll = std::atan2(rot(2, 1), rot(2, 2));
    double pitch = asin(-rot(2, 0));
    double yaw = std::atan2(rot(1, 0), rot(0, 0));
    return Eigen::Vector3d(roll, pitch, yaw);
  };

  success_ = false;
  Eigen::Vector3d xyz = init_guess.block<3, 1>(0, 3);
  Eigen::Matrix3d rotation = init_guess.block<3, 3>(0, 0);
  Eigen::Vector3d rpy = rotate2rpy(rotation);
  Eigen::AngleAxisf rollAngle(rpy(0), Eigen::Vector3f::UnitX());
  Eigen::AngleAxisf pitchAngle(rpy(1), Eigen::Vector3f::UnitY());
  std::vector<Eigen::Matrix4f> candidates;
  Eigen::Matrix4f temp_pose;

  RCLCPP_INFO(this->get_logger(), "initial guess: %f, %f, %f, %f, %f, %f",
              xyz(0), xyz(1), xyz(2), rpy(0), rpy(1), rpy(2));

  for (int i = -1; i <= 1; i++) {
    int yaw_steps = static_cast<int>(yaw_offset_ / yaw_resolution_);
    for (int j = -1; j <= 1; j++) {
      for (int k = -yaw_steps; k <= yaw_steps; k++) {
        Eigen::Vector3f pos(xyz(0) + i * xy_offset_, xyz(1) + j * xy_offset_,
                            xyz(2));
        Eigen::AngleAxisf yawAngle(rpy(2) + k * yaw_resolution_,
                                   Eigen::Vector3f::UnitZ());
        temp_pose.setIdentity();
        temp_pose.block<3, 3>(0, 0) =
            (rollAngle * pitchAngle * yawAngle).toRotationMatrix();
        temp_pose.block<3, 1>(0, 3) = pos;
        candidates.push_back(temp_pose);
      }
    }
  }
  pcl::PointCloud<pcl::PointXYZI>::Ptr rough_source(
      new pcl::PointCloud<pcl::PointXYZI>);
  pcl::PointCloud<pcl::PointXYZI>::Ptr refine_source(
      new pcl::PointCloud<pcl::PointXYZI>);

  voxel_rough_filter_.setInputCloud(source);
  voxel_rough_filter_.filter(*rough_source);
  voxel_refine_filter_.setInputCloud(source);
  voxel_refine_filter_.filter(*refine_source);

  PointCloudXYZIN::Ptr rough_source_norm = addNorm(rough_source);
  PointCloudXYZIN::Ptr refine_source_norm = addNorm(refine_source);
  PointCloudXYZIN::Ptr align_point(new PointCloudXYZIN);

  Eigen::Matrix4f best_rough_transform;
  double best_rough_score = 10.0;
  bool rough_converge = false;
  auto tic = std::chrono::system_clock::now();
  for (Eigen::Matrix4f &init_pose : candidates) {
    icp_rough_.setInputSource(rough_source_norm);
    icp_rough_.align(*align_point, init_pose);
    if (!icp_rough_.hasConverged())
      continue;
    double rough_score = icp_rough_.getFitnessScore();
    if (rough_score > 2 * thresh_)
      continue;
    if (rough_score < best_rough_score) {
      best_rough_score = rough_score;
      rough_converge = true;
      best_rough_transform = icp_rough_.getFinalTransformation();
    }
  }

  if (!rough_converge)
    return Eigen::Matrix4d::Zero();

  icp_refine_.setInputSource(refine_source_norm);
  icp_refine_.align(*align_point, best_rough_transform);
  score_ = icp_refine_.getFitnessScore();

  if (!icp_refine_.hasConverged())
    return Eigen::Matrix4d::Zero();
  if (score_ > thresh_)
    return Eigen::Matrix4d::Zero();
  success_ = true;
  auto toc = std::chrono::system_clock::now();
  std::chrono::duration<double> duration = toc - tic;
  RCLCPP_INFO(this->get_logger(), "align used: %f ms", duration.count() * 1000);
  RCLCPP_INFO(this->get_logger(), "score: %f", score_);

  return icp_refine_.getFinalTransformation().cast<double>();
}

PointCloudXYZIN::Ptr
IcpNode::addNorm(pcl::PointCloud<pcl::PointXYZI>::Ptr cloud) {
  pcl::PointCloud<pcl::Normal>::Ptr normals(new pcl::PointCloud<pcl::Normal>);
  pcl::search::KdTree<pcl::PointXYZI>::Ptr searchTree(
      new pcl::search::KdTree<pcl::PointXYZI>);
  searchTree->setInputCloud(cloud);

  pcl::NormalEstimation<pcl::PointXYZI, pcl::Normal> normalEstimator;
  normalEstimator.setInputCloud(cloud);
  normalEstimator.setSearchMethod(searchTree);
  normalEstimator.setKSearch(15);
  normalEstimator.compute(*normals);
  PointCloudXYZIN::Ptr out(new PointCloudXYZIN);
  pcl::concatenateFields(*cloud, *normals, *out);
  return out;
}

} // namespace icp

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(icp::IcpNode)
