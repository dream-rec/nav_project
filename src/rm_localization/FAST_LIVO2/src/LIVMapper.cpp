/*
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#include "LIVMapper.h"
#include <sensor_msgs/msg/compressed_image.hpp>
#include <opencv2/imgcodecs.hpp>

LIVMapper::LIVMapper(rclcpp::Node::SharedPtr &nh)
    : nh_(nh), extT(0, 0, 0),
      extR(M3D::Identity())
{
  extrinT.assign(3, 0.0);
  extrinR.assign(9, 0.0);
  cameraextrinT.assign(3, 0.0);
  cameraextrinR.assign(9, 0.0);

  p_pre.reset(new Preprocess());
  p_imu.reset(new ImuProcess());

  readParameters(nh);
  VoxelMapConfig voxel_config;
  loadVoxelConfig(nh, voxel_config);

  visual_sub_map.reset(new PointCloudXYZI());
  feats_undistort.reset(new PointCloudXYZI());
  feats_down_body.reset(new PointCloudXYZI());
  feats_down_world.reset(new PointCloudXYZI());
  pcl_w_wait_pub.reset(new PointCloudXYZI());
  pcl_wait_pub.reset(new PointCloudXYZI());
  pcl_wait_save.reset(new PointCloudXYZRGB());
  pcl_wait_save_intensity.reset(new PointCloudXYZI());
  voxelmap_manager.reset(new VoxelMapManager(voxel_config, voxel_map));
  vio_manager.reset(new VIOManager());
  root_dir = ROOT_DIR;
  initializeFiles();
  initializeComponents();
  path.header.stamp = nh->now();
  path.header.frame_id = "lidar_odom";
}

LIVMapper::~LIVMapper() {}

void LIVMapper::readParameters(rclcpp::Node::SharedPtr &nh)
{
  lid_topic = nh->declare_parameter<string>("common.lid_topic", "/livox/lidar");
  imu_topic = nh->declare_parameter<string>("common.imu_topic", "/livox/imu");
  ros_driver_fix_en = nh->declare_parameter<bool>("common.ros_driver_bug_fix", false);
  img_en = nh->declare_parameter<int>("common.img_en", 1);
  lidar_en = nh->declare_parameter<int>("common.lidar_en", 1);
  img_topic = nh->declare_parameter<string>("common.img_topic", "/left_camera/image");
  use_compressed_img = nh->declare_parameter<bool>("common.use_compressed_img", false);

  normal_en = nh->declare_parameter<bool>("vio.normal_en", true);
  inverse_composition_en = nh->declare_parameter<bool>("vio.inverse_composition_en", false);
  max_iterations = nh->declare_parameter<int>("vio.max_iterations", 5);
  IMG_POINT_COV = nh->declare_parameter<double>("vio.img_point_cov", 100.0);
  raycast_en = nh->declare_parameter<bool>("vio.raycast_en", false);
  exposure_estimate_en = nh->declare_parameter<bool>("vio.exposure_estimate_en", true);
  inv_expo_cov = nh->declare_parameter<double>("vio.inv_expo_cov", 0.2);
  grid_size = nh->declare_parameter<int>("vio.grid_size", 5);
  grid_n_height = nh->declare_parameter<int>("vio.grid_n_height", 17);
  patch_pyrimid_level = nh->declare_parameter<int>("vio.patch_pyrimid_level", 3);
  patch_size = nh->declare_parameter<int>("vio.patch_size", 8);
  outlier_threshold = nh->declare_parameter<double>("vio.outlier_threshold", 1000.0);
  
  // VIO自适应降频参数
  vio_frame_skip = nh->declare_parameter<int>("vio.vio_frame_skip", 1);
  vio_adaptive_skip = nh->declare_parameter<bool>("vio.vio_adaptive_skip", true);
  RCLCPP_INFO(nh->get_logger(), "VIO frame skip: %d, adaptive: %s", 
              vio_frame_skip, vio_adaptive_skip ? "true" : "false");

  exposure_time_init = nh->declare_parameter<double>("time_offset.exposure_time_init", 0.0);
  img_time_offset = nh->declare_parameter<double>("time_offset.img_time_offset", 0.0);
  imu_time_offset = nh->declare_parameter<double>("time_offset.imu_time_offset", 0.0);
  imu_prop_enable = nh->declare_parameter<bool>("uav.imu_rate_odom", false);
  gravity_align_en = nh->declare_parameter<bool>("uav.gravity_align_en", false);

  seq_name = nh->declare_parameter<string>("evo.seq_name", "01");
  pose_output_en = nh->declare_parameter<bool>("evo.pose_output_en", false);
  gyr_cov = nh->declare_parameter<double>("imu.gyr_cov", 1.0);
  acc_cov = nh->declare_parameter<double>("imu.acc_cov", 1.0);
  imu_int_frame = nh->declare_parameter<int>("imu.imu_int_frame", 3);
  imu_en = nh->declare_parameter<bool>("imu.imu_en", false);
  gravity_est_en = nh->declare_parameter<bool>("imu.gravity_est_en", true);
  ba_bg_est_en = nh->declare_parameter<bool>("imu.ba_bg_est_en", true);

  p_pre->blind = nh->declare_parameter<double>("preprocess.blind", 0.01);
  filter_size_surf_min = nh->declare_parameter<double>("preprocess.filter_size_surf", 0.5);
  p_pre->lidar_type = nh->declare_parameter<int>("preprocess.lidar_type", AVIA);
  p_pre->N_SCANS = nh->declare_parameter<int>("preprocess.scan_line", 6);
  p_pre->point_filter_num = nh->declare_parameter<int>("preprocess.point_filter_num", 3);
  p_pre->feature_enabled = nh->declare_parameter<bool>("preprocess.feature_extract_enabled", false);

  pcd_save_interval = nh->declare_parameter<int>("pcd_save.interval", -1);
  pcd_save_en = nh->declare_parameter<bool>("pcd_save.pcd_save_en", false);
  colmap_output_en = nh->declare_parameter<bool>("pcd_save.colmap_output_en", false);
  filter_size_pcd = nh->declare_parameter<double>("pcd_save.filter_size_pcd", 0.5);
  extrinT = nh->declare_parameter<vector<double>>("extrin_calib.extrinsic_T", vector<double>());
  extrinR = nh->declare_parameter<vector<double>>("extrin_calib.extrinsic_R", vector<double>());
  cameraextrinT = nh->declare_parameter<vector<double>>("extrin_calib.Pcl", vector<double>());
  cameraextrinR = nh->declare_parameter<vector<double>>("extrin_calib.Rcl", vector<double>());
  plot_time = nh->declare_parameter<double>("debug.plot_time", -10.0);
  frame_cnt = nh->declare_parameter<int>("debug.frame_cnt", 6);

  blind_rgb_points = nh->declare_parameter<double>("publish.blind_rgb_points", 0.01);
  pub_scan_num = nh->declare_parameter<int>("publish.pub_scan_num", 1);
  pub_effect_point_en = nh->declare_parameter<bool>("publish.pub_effect_point_en", false);
  dense_map_en = nh->declare_parameter<bool>("publish.dense_map_en", false);

  // LRU内存管理配置参数
  lru_size = nh->declare_parameter<int>("lru_config.lru_size", 1000000);
  lru_enabled = nh->declare_parameter<bool>("lru_config.lru_enabled", true);

  p_pre->blind_sqr = p_pre->blind * p_pre->blind;
}

void LIVMapper::initializeComponents()
{
  downSizeFilterSurf.setLeafSize(filter_size_surf_min, filter_size_surf_min, filter_size_surf_min);
  extT << VEC_FROM_ARRAY(extrinT);
  extR << MAT_FROM_ARRAY(extrinR);

  voxelmap_manager->extT_ << VEC_FROM_ARRAY(extrinT);
  voxelmap_manager->extR_ << MAT_FROM_ARRAY(extrinR);
  
  // 设置LRU内存管理参数
  voxelmap_manager->lru_size_ = lru_size;
  voxelmap_manager->lru_enabled_ = lru_enabled;
  std::cout << "[ LRU Config ] VoxelMap LRU enabled: " << lru_enabled << ", size: " << lru_size << std::endl;

  if (!vk::camera_loader::loadFromRosNs(nh_, "camera", vio_manager->cam))
    throw std::runtime_error("Camera model not correctly specified.");

  vio_manager->grid_size = grid_size;
  vio_manager->patch_size = patch_size;
  vio_manager->outlier_threshold = outlier_threshold;
  vio_manager->setImuToLidarExtrinsic(extT, extR);
  vio_manager->setLidarToCameraExtrinsic(cameraextrinR, cameraextrinT);
  vio_manager->state = &_state;
  vio_manager->state_propagat = &state_propagat;
  vio_manager->max_iterations = max_iterations;
  vio_manager->img_point_cov = IMG_POINT_COV;
  vio_manager->normal_en = normal_en;
  vio_manager->inverse_composition_en = inverse_composition_en;
  vio_manager->raycast_en = raycast_en;
  vio_manager->grid_n_width = grid_n_width;
  vio_manager->grid_n_height = grid_n_height;
  vio_manager->patch_pyrimid_level = patch_pyrimid_level;
  vio_manager->exposure_estimate_en = exposure_estimate_en;
  vio_manager->colmap_output_en = colmap_output_en;
  
  // 设置VIO的LRU内存管理参数
  vio_manager->lru_size_ = lru_size;
  vio_manager->lru_enabled_ = lru_enabled;
  std::cout << "[ LRU Config ] VIO LRU enabled: " << lru_enabled << ", size: " << lru_size << std::endl;
  
  vio_manager->initializeVIO();

  p_imu->set_extrinsic(extT, extR);
  p_imu->set_gyr_cov_scale(V3D(gyr_cov, gyr_cov, gyr_cov));
  p_imu->set_acc_cov_scale(V3D(acc_cov, acc_cov, acc_cov));
  p_imu->set_inv_expo_cov(inv_expo_cov);
  p_imu->set_gyr_bias_cov(V3D(0.0001, 0.0001, 0.0001));
  p_imu->set_acc_bias_cov(V3D(0.0001, 0.0001, 0.0001));
  p_imu->set_imu_init_frame_num(imu_int_frame);

  if (!imu_en)
    p_imu->disable_imu();
  if (!gravity_est_en)
    p_imu->disable_gravity_est();
  if (!ba_bg_est_en)
    p_imu->disable_bias_est();
  if (!exposure_estimate_en)
    p_imu->disable_exposure_est();

  slam_mode_ = (img_en && lidar_en) ? LIVO : imu_en ? ONLY_LIO
                                                    : ONLY_LO;
}

void LIVMapper::initializeFiles()
{
  if (pcd_save_en && colmap_output_en)
  {
    const std::string folderPath = std::string(ROOT_DIR) + "/scripts/colmap_output.sh";

    std::string chmodCommand = "chmod +x " + folderPath;

    int chmodRet = system(chmodCommand.c_str());
    if (chmodRet != 0)
    {
      std::cerr << "Failed to set execute permissions for the script." << std::endl;
      return;
    }

    int executionRet = system(folderPath.c_str());
    if (executionRet != 0)
    {
      std::cerr << "Failed to execute the script." << std::endl;
      return;
    }
  }
  if (colmap_output_en)
    fout_points.open(std::string(ROOT_DIR) + "Log/Colmap/sparse/0/points3D.txt", std::ios::out);
  if (pcd_save_interval > 0)
    fout_pcd_pos.open(std::string(ROOT_DIR) + "Log/PCD/scans_pos.json", std::ios::out);
  fout_pre.open(DEBUG_FILE_DIR("mat_pre.txt"), std::ios::out);
  fout_out.open(DEBUG_FILE_DIR("mat_out.txt"), std::ios::out);
}

void LIVMapper::initializeSubscribersAndPublishers(rclcpp::Node::SharedPtr &nh, image_transport::ImageTransport &it)
{
  // 使用较小的队列大小，防止数据积压导致延迟累积
  // LiDAR: 10Hz, 队列15 = 1.5秒缓冲
  // IMU: 200Hz, 队列400 = 2秒缓冲  
  // Image: 10Hz, 队列10 = 1秒缓冲 (VIO瓶颈时进一步减小)
  const size_t lidar_queue_size = 15;
  const size_t imu_queue_size = 400;
  const size_t img_queue_size = 10;
  
  RCLCPP_INFO(nh->get_logger(), "Queue sizes - LiDAR: %zu, IMU: %zu, Image: %zu", 
              lidar_queue_size, imu_queue_size, img_queue_size);

  if (p_pre->lidar_type == AVIA)
  {
    sub_lv_pcl =  nh->create_subscription<livox_ros_driver2::msg::CustomMsg>(lid_topic, lidar_queue_size, std::bind(&LIVMapper::livox_pcl_cbk, this, std::placeholders::_1));
  }
  else
  {
    sub_pcl =  nh->create_subscription<sensor_msgs::msg::PointCloud2>(lid_topic, lidar_queue_size, std::bind(&LIVMapper::standard_pcl_cbk, this, std::placeholders::_1));
  }
  sub_imu = nh->create_subscription<sensor_msgs::msg::Imu>(imu_topic, imu_queue_size, std::bind(&LIVMapper::imu_cbk, this, std::placeholders::_1));
  
  // 根据 use_compressed_img 参数决定订阅原始图像还是压缩图像
  if (use_compressed_img) {
    // 使用压缩图像：直接订阅 img_topic (应为 /camera/image_color/compressed)
    sub_compressed_img = nh->create_subscription<sensor_msgs::msg::CompressedImage>(
        img_topic, img_queue_size, 
        std::bind(&LIVMapper::compressed_img_cbk, this, std::placeholders::_1));
    RCLCPP_INFO(nh->get_logger(), "Subscribing to COMPRESSED image topic: %s", img_topic.c_str());
  } else {
    // 使用原始图像
    sub_img = nh->create_subscription<sensor_msgs::msg::Image>(img_topic, img_queue_size, std::bind(&LIVMapper::img_cbk, this, std::placeholders::_1));
    RCLCPP_INFO(nh->get_logger(), "Subscribing to RAW image topic: %s", img_topic.c_str());
  }

  pubLaserCloudFullRes = nh->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_registered", 100);
  pubNormal = nh->create_publisher<visualization_msgs::msg::MarkerArray>("visualization_marker", 100);
  pubSubVisualMap = nh->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_visual_sub_map_before", 100);
  pubLaserCloudEffect = nh->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_effected", 100);
  pubLaserCloudMap = nh->create_publisher<sensor_msgs::msg::PointCloud2>("/Laser_map", 100);
  pubOdomAftMapped = nh->create_publisher<nav_msgs::msg::Odometry>("/aft_mapped_to_init", 10);
  pubPath = nh->create_publisher<nav_msgs::msg::Path>("/path", 10);
  plane_pub = nh->create_publisher<visualization_msgs::msg::Marker>("/planner_normal", 1);
  voxel_pub = nh->create_publisher<visualization_msgs::msg::MarkerArray>("/voxels", 1);
  pubLaserCloudDyn = nh->create_publisher<sensor_msgs::msg::PointCloud2>("/dyn_obj", 100);
  pubLaserCloudDynRmed = nh->create_publisher<sensor_msgs::msg::PointCloud2>("/dyn_obj_removed", 100);
  pubLaserCloudDynDbg = nh->create_publisher<sensor_msgs::msg::PointCloud2>("/dyn_obj_dbg_hist", 100);
  mavros_pose_publisher = nh->create_publisher<geometry_msgs::msg::PoseStamped>("/mavros/vision_pose/pose", 10);
  pubImage = it.advertise("/rgb_img", 1);
  pubImuPropOdom = nh->create_publisher<nav_msgs::msg::Odometry>("/LIVO2/imu_propagate", 10000);
  imu_prop_timer = nh->create_wall_timer(std::chrono::milliseconds(4), std::bind(&LIVMapper::imu_prop_callback, this));
  voxelmap_manager->voxel_map_pub_ = nh->create_publisher<visualization_msgs::msg::MarkerArray>("/planes", 10000);
  
  // 初始化电梯模式服务
  initElevatorModeService();
}

void LIVMapper::handleFirstFrame()
{
  if (!is_first_frame)
  {
    _first_lidar_time = LidarMeasures.last_lio_update_time;
    p_imu->first_lidar_time = _first_lidar_time; // Only for IMU data log
    is_first_frame = true;
    cout << "FIRST LIDAR FRAME!" << endl;
  }
}

void LIVMapper::gravityAlignment()
{
  if (!p_imu->imu_need_init && !gravity_align_finished)
  {
    std::cout << "Gravity Alignment Starts" << std::endl;
    V3D ez(0, 0, -1), gz(_state.gravity);
    Quaterniond G_q_I0 = Quaterniond::FromTwoVectors(gz, ez);
    M3D G_R_I0 = G_q_I0.toRotationMatrix();

    _state.pos_end = G_R_I0 * _state.pos_end;
    _state.rot_end = G_R_I0 * _state.rot_end;
    _state.vel_end = G_R_I0 * _state.vel_end;
    _state.gravity = G_R_I0 * _state.gravity;
    gravity_align_finished = true;
    std::cout << "Gravity Alignment Finished" << std::endl;
  }
}

void LIVMapper::processImu()
{
  // double t0 = omp_get_wtime();

  p_imu->Process2(LidarMeasures, _state, feats_undistort);

  if (gravity_align_en)
    gravityAlignment();

  state_propagat = _state;
  voxelmap_manager->state_ = _state;
  voxelmap_manager->feats_undistort_ = feats_undistort;

  // double t_prop = omp_get_wtime();

  // std::cout << "[ Mapping ] feats_undistort: " << feats_undistort->size() << std::endl;
  // std::cout << "[ Mapping ] predict cov: " << _state.cov.diagonal().transpose() << std::endl;
  // std::cout << "[ Mapping ] predict sta: " << state_propagat.pos_end.transpose() << state_propagat.vel_end.transpose() << std::endl;
}

void LIVMapper::stateEstimationAndMapping()
{
  switch (LidarMeasures.lio_vio_flg)
  {
  case VIO:
    handleVIO();
    break;
  case LIO:
  case LO:
    handleLIO();
    break;
  }
}

void LIVMapper::handleVIO()
{
  euler_cur = RotMtoEuler(_state.rot_end);
  fout_pre << std::setw(20) << LidarMeasures.last_lio_update_time - _first_lidar_time << " " << euler_cur.transpose() * 57.3 << " "
           << _state.pos_end.transpose() << " " << _state.vel_end.transpose() << " " << _state.bias_g.transpose() << " "
           << _state.bias_a.transpose() << " " << V3D(_state.inv_expo_time, 0, 0).transpose() << std::endl;

  if (pcl_w_wait_pub->empty() || (pcl_w_wait_pub == nullptr))
  {
    std::cout << "[ VIO ] No point!!!" << std::endl;
    return;
  }

  // ======================== VIO自适应降频控制 ========================
  vio_frame_counter++;
  int current_skip = vio_frame_skip;
  
  // 自适应模式：根据上次处理时间动态调整
  if (vio_adaptive_skip && last_vio_process_time > 0)
  {
    // 如果上次处理超过120ms，自动增加跳帧
    if (last_vio_process_time > 120.0)
    {
      current_skip = std::max(vio_frame_skip, 2);  // 至少跳1帧
      RCLCPP_WARN_THROTTLE(nh_->get_logger(), *nh_->get_clock(), 2000,
                           "[VIO-ADAPTIVE] Processing slow (%.1fms), skip=%d", 
                           last_vio_process_time, current_skip);
    }
    // 如果上次处理超过150ms，跳更多帧
    else if (last_vio_process_time > 150.0)
    {
      current_skip = std::max(vio_frame_skip, 3);
    }
  }
  
  // 判断是否跳过本帧VIO
  if (vio_frame_counter % current_skip != 0)
  {
    // 跳过VIO但仍然发布LIO的结果（保持里程计连续性）
    std::cout << "[ VIO-SKIP ] Frame " << vio_frame_counter << " (skip=" << current_skip << ")" << std::endl;
    
    // 即使跳过VIO，也要发布点云和里程计
    publish_frame_world(pubLaserCloudFullRes, vio_manager);
    return;
  }
  // ==================================================================

  std::cout << "[ VIO ] Frame " << vio_frame_counter << ", Raw feature num: " << pcl_w_wait_pub->points.size() << std::endl;

  if (fabs((LidarMeasures.last_lio_update_time - _first_lidar_time) - plot_time) < (frame_cnt / 2 * 0.1))
  {
    vio_manager->plot_flag = true;
  }
  else
  {
    vio_manager->plot_flag = false;
  }

  // 记录VIO处理开始时间
  double vio_start_time = omp_get_wtime();

  // 根据LRU配置选择使用LRU版本还是普通版本的视觉处理
  if (lru_enabled)
  {
    // LRU模式: 使用LRU版本的processFrame，传入vm_map_而非voxel_map_
    vio_manager->processFrameLRU(LidarMeasures.measures.back().img, _pv_list, voxelmap_manager->vm_map_, LidarMeasures.last_lio_update_time - _first_lidar_time);
    std::cout << "[ VIO-LRU ] Visual feature map size: " << vio_manager->vp_data_.size() << "/" << vio_manager->lru_size_ << std::endl;
  }
  else
  {
    // 非LRU模式: 使用原始processFrame
    vio_manager->processFrame(LidarMeasures.measures.back().img, _pv_list, voxelmap_manager->voxel_map_, LidarMeasures.last_lio_update_time - _first_lidar_time);
  }
  
  // 记录VIO处理耗时
  last_vio_process_time = (omp_get_wtime() - vio_start_time) * 1000.0;
  std::cout << "[ VIO-TIME ] Processing time: " << std::fixed << std::setprecision(1) << last_vio_process_time << " ms" << std::endl;

  if (imu_prop_enable)
  {
    ekf_finish_once = true;
    latest_ekf_state = _state;
    latest_ekf_time = LidarMeasures.last_lio_update_time;
    state_update_flg = true;
  }

  // int size_sub_map = vio_manager->visual_sub_map_cur.size();
  // visual_sub_map->reserve(size_sub_map);
  // for (int i = 0; i < size_sub_map; i++)
  // {
  //   PointType temp_map;
  //   temp_map.x = vio_manager->visual_sub_map_cur[i]->pos_[0];
  //   temp_map.y = vio_manager->visual_sub_map_cur[i]->pos_[1];
  //   temp_map.z = vio_manager->visual_sub_map_cur[i]->pos_[2];
  //   temp_map.intensity = 0.;
  //   visual_sub_map->push_back(temp_map);
  // }

  publish_frame_world(pubLaserCloudFullRes, vio_manager);
  publish_img_rgb(pubImage, vio_manager);

  euler_cur = RotMtoEuler(_state.rot_end);
  fout_out << std::setw(20) << LidarMeasures.last_lio_update_time - _first_lidar_time << " " << euler_cur.transpose() * 57.3 << " "
           << _state.pos_end.transpose() << " " << _state.vel_end.transpose() << " " << _state.bias_g.transpose() << " "
           << _state.bias_a.transpose() << " " << V3D(_state.inv_expo_time, 0, 0).transpose() << " " << feats_undistort->points.size() << std::endl;
}

void LIVMapper::handleLIO()
{
  euler_cur = RotMtoEuler(_state.rot_end);
  fout_pre << setw(20) << LidarMeasures.last_lio_update_time - _first_lidar_time << " " << euler_cur.transpose() * 57.3 << " "
           << _state.pos_end.transpose() << " " << _state.vel_end.transpose() << " " << _state.bias_g.transpose() << " "
           << _state.bias_a.transpose() << " " << V3D(_state.inv_expo_time, 0, 0).transpose() << endl;

  if (feats_undistort->empty() || (feats_undistort == nullptr))
  {
    std::cout << "[ LIO ]: No point!!!" << std::endl;
    return;
  }

  double t0 = omp_get_wtime();

  downSizeFilterSurf.setInputCloud(feats_undistort);
  downSizeFilterSurf.filter(*feats_down_body);

  double t_down = omp_get_wtime();

  feats_down_size = feats_down_body->points.size();
  voxelmap_manager->feats_down_body_ = feats_down_body;
  transformLidar(_state.rot_end, _state.pos_end, feats_down_body, feats_down_world);
  voxelmap_manager->feats_down_world_ = feats_down_world;
  voxelmap_manager->feats_down_size_ = feats_down_size;

  if (!lidar_map_inited)
  {
    lidar_map_inited = true;
    // 根据LRU配置选择使用LRU版本还是普通版本
    if (lru_enabled)
    {
      voxelmap_manager->BuildVoxelMapLRU();
    }
    else
    {
      voxelmap_manager->BuildVoxelMap();
    }
  }

  double t1 = omp_get_wtime();

  // 根据LRU配置选择使用LRU版本还是普通版本的状态估计
  if (lru_enabled)
  {
    voxelmap_manager->StateEstimationLRU(state_propagat);
  }
  else
  {
    voxelmap_manager->StateEstimation(state_propagat);
  }
  _state = voxelmap_manager->state_;
  _pv_list = voxelmap_manager->pv_list_;

  double t2 = omp_get_wtime();

  if (imu_prop_enable)
  {
    ekf_finish_once = true;
    latest_ekf_state = _state;
    latest_ekf_time = LidarMeasures.last_lio_update_time;
    state_update_flg = true;
  }

  if (pose_output_en)
  {
    static bool pos_opend = false;
    static int ocount = 0;
    std::ofstream outFile, evoFile;
    if (!pos_opend)
    {
      evoFile.open(std::string(ROOT_DIR) + "Log/result/" + seq_name + ".txt", std::ios::out);
      pos_opend = true;
      if (!evoFile.is_open())
        RCLCPP_ERROR(nh_->get_logger(), "open fail\n");
    }
    else
    {
      evoFile.open(std::string(ROOT_DIR) + "Log/result/" + seq_name + ".txt", std::ios::app);
      if (!evoFile.is_open())
        RCLCPP_ERROR(nh_->get_logger(), "open fail\n");
    }
    Eigen::Matrix4d outT;
    Eigen::Quaterniond q(_state.rot_end);
    evoFile << std::fixed;
    evoFile << LidarMeasures.last_lio_update_time << " " << _state.pos_end[0] << " " << _state.pos_end[1] << " " << _state.pos_end[2] << " "
            << q.x() << " " << q.y() << " " << q.z() << " " << q.w() << std::endl;
  }

  euler_cur = RotMtoEuler(_state.rot_end);
  {
    tf2::Quaternion q;
    q.setRPY(euler_cur(0), euler_cur(1), euler_cur(2));
    geoQuat = tf2::toMsg(q);
  }
  publish_odometry(pubOdomAftMapped);

  double t3 = omp_get_wtime();

  PointCloudXYZI::Ptr world_lidar(new PointCloudXYZI());
  transformLidar(_state.rot_end, _state.pos_end, feats_down_body, world_lidar);
  for (size_t i = 0; i < world_lidar->points.size(); i++)
  {
    voxelmap_manager->pv_list_[i].point_w << world_lidar->points[i].x, world_lidar->points[i].y, world_lidar->points[i].z;
    M3D point_crossmat = voxelmap_manager->cross_mat_list_[i];
    M3D var = voxelmap_manager->body_cov_list_[i];
    var = (_state.rot_end * extR) * var * (_state.rot_end * extR).transpose() +
          (-point_crossmat) * _state.cov.block<3, 3>(0, 0) * (-point_crossmat).transpose() + _state.cov.block<3, 3>(3, 3);
    voxelmap_manager->pv_list_[i].var = var;
  }
  // 根据LRU配置选择使用LRU版本还是普通版本的体素地图更新
  if (lru_enabled)
  {
    voxelmap_manager->UpdateVoxelMapLRU(voxelmap_manager->pv_list_);
    std::cout << "[ LIO-LRU ] Update Voxel Map (LRU cache size: " << voxelmap_manager->vm_data_.size() << "/" << voxelmap_manager->lru_size_ << ")" << std::endl;
  }
  else
  {
    voxelmap_manager->UpdateVoxelMap(voxelmap_manager->pv_list_);
    std::cout << "[ LIO ] Update Voxel Map" << std::endl;
  }
  _pv_list = voxelmap_manager->pv_list_;

  double t4 = omp_get_wtime();

  if (voxelmap_manager->config_setting_.map_sliding_en)
  {
    voxelmap_manager->mapSliding();
  }

  PointCloudXYZI::Ptr laserCloudFullRes(dense_map_en ? feats_undistort : feats_down_body);
  int size = laserCloudFullRes->points.size();
  PointCloudXYZI::Ptr laserCloudWorld(new PointCloudXYZI(size, 1));

  for (int i = 0; i < size; i++)
  {
    RGBpointBodyToWorld(&laserCloudFullRes->points[i], &laserCloudWorld->points[i]);
  }
  *pcl_w_wait_pub = *laserCloudWorld;

  if (!img_en)
    publish_frame_world(pubLaserCloudFullRes, vio_manager);
  if (pub_effect_point_en)
    publish_effect_world(pubLaserCloudEffect, voxelmap_manager->ptpl_list_);
  if (voxelmap_manager->config_setting_.is_pub_plane_map_)
    voxelmap_manager->pubVoxelMap();
  publish_path(pubPath);
  publish_mavros(mavros_pose_publisher);

  frame_num++;
  aver_time_consu = aver_time_consu * (frame_num - 1) / frame_num + (t4 - t0) / frame_num;

  // aver_time_icp = aver_time_icp * (frame_num - 1) / frame_num + (t2 - t1) / frame_num;
  // aver_time_map_inre = aver_time_map_inre * (frame_num - 1) / frame_num + (t4 - t3) / frame_num;
  // aver_time_solve = aver_time_solve * (frame_num - 1) / frame_num + (solve_time) / frame_num;
  // aver_time_const_H_time = aver_time_const_H_time * (frame_num - 1) / frame_num + solve_const_H_time / frame_num;
  // printf("[ mapping time ]: per scan: propagation %0.6f downsample: %0.6f match: %0.6f solve: %0.6f  ICP: %0.6f  map incre: %0.6f total: %0.6f \n"
  //         "[ mapping time ]: average: icp: %0.6f construct H: %0.6f, total: %0.6f \n",
  //         t_prop - t0, t1 - t_prop, match_time, solve_time, t3 - t1, t5 - t3, t5 - t0, aver_time_icp, aver_time_const_H_time, aver_time_consu);

  // printf("\033[1;36m[ LIO mapping time ]: current scan: icp: %0.6f secs, map incre: %0.6f secs, total: %0.6f secs.\033[0m\n"
  //         "\033[1;36m[ LIO mapping time ]: average: icp: %0.6f secs, map incre: %0.6f secs, total: %0.6f secs.\033[0m\n",
  //         t2 - t1, t4 - t3, t4 - t0, aver_time_icp, aver_time_map_inre, aver_time_consu);
  printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
  printf("\033[1;34m|                         LIO Mapping Time                    |\033[0m\n");
  printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
  printf("\033[1;34m| %-29s | %-27s |\033[0m\n", "Algorithm Stage", "Time (secs)");
  printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
  printf("\033[1;36m| %-29s | %-27f |\033[0m\n", "DownSample", t_down - t0);
  printf("\033[1;36m| %-29s | %-27f |\033[0m\n", "ICP", t2 - t1);
  printf("\033[1;36m| %-29s | %-27f |\033[0m\n", "updateVoxelMap", t4 - t3);
  printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
  printf("\033[1;36m| %-29s | %-27f |\033[0m\n", "Current Total Time", t4 - t0);
  printf("\033[1;36m| %-29s | %-27f |\033[0m\n", "Average Total Time", aver_time_consu);
  printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");

  euler_cur = RotMtoEuler(_state.rot_end);
  fout_out << std::setw(20) << LidarMeasures.last_lio_update_time - _first_lidar_time << " " << euler_cur.transpose() * 57.3 << " "
           << _state.pos_end.transpose() << " " << _state.vel_end.transpose() << " " << _state.bias_g.transpose() << " "
           << _state.bias_a.transpose() << " " << V3D(_state.inv_expo_time, 0, 0).transpose() << " " << feats_undistort->points.size() << std::endl;
}

void LIVMapper::savePCD()
{
  if (pcd_save_en && (pcl_wait_save->points.size() > 0 || pcl_wait_save_intensity->points.size() > 0) && pcd_save_interval < 0)
  {
    std::string raw_points_dir = std::string(ROOT_DIR) + "Log/PCD/all_raw_points.pcd";
    std::string downsampled_points_dir = std::string(ROOT_DIR) + "Log/PCD/all_downsampled_points.pcd";
    pcl::PCDWriter pcd_writer;

    if (img_en)
    {
      pcl::PointCloud<pcl::PointXYZRGB>::Ptr downsampled_cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
      pcl::VoxelGrid<pcl::PointXYZRGB> voxel_filter;
      voxel_filter.setInputCloud(pcl_wait_save);
      voxel_filter.setLeafSize(filter_size_pcd, filter_size_pcd, filter_size_pcd);
      voxel_filter.filter(*downsampled_cloud);

      pcd_writer.writeBinary(raw_points_dir, *pcl_wait_save); // Save the raw point cloud data
      std::cout << GREEN << "Raw point cloud data saved to: " << raw_points_dir
                << " with point count: " << pcl_wait_save->points.size() << RESET << std::endl;

      pcd_writer.writeBinary(downsampled_points_dir, *downsampled_cloud); // Save the downsampled point cloud data
      std::cout << GREEN << "Downsampled point cloud data saved to: " << downsampled_points_dir
                << " with point count after filtering: " << downsampled_cloud->points.size() << RESET << std::endl;

      if (colmap_output_en)
      {
        fout_points << "# 3D point list with one line of data per point\n";
        fout_points << "#  POINT_ID, X, Y, Z, R, G, B, ERROR\n";
        for (size_t i = 0; i < downsampled_cloud->size(); ++i)
        {
          const auto &point = downsampled_cloud->points[i];
          fout_points << i << " "
                      << std::fixed << std::setprecision(6)
                      << point.x << " " << point.y << " " << point.z << " "
                      << static_cast<int>(point.r) << " "
                      << static_cast<int>(point.g) << " "
                      << static_cast<int>(point.b) << " "
                      << 0 << std::endl;
        }
      }
    }
    else
    {
      pcd_writer.writeBinary(raw_points_dir, *pcl_wait_save_intensity);
      std::cout << GREEN << "Raw point cloud data saved to: " << raw_points_dir
                << " with point count: " << pcl_wait_save_intensity->points.size() << RESET << std::endl;
    }
  }
}

void LIVMapper::run()
{
  rclcpp::Rate rate(5000);
  while (rclcpp::ok())
  {
    rclcpp::spin_some(nh_);
    if (!sync_packages(LidarMeasures))
    {
      rate.sleep();
      continue;
    }
    handleFirstFrame();

    processImu();

    // if (!p_imu->imu_time_init) continue;

    stateEstimationAndMapping();
  }
  savePCD();
}

void LIVMapper::prop_imu_once(StatesGroup &imu_prop_state, const double dt, V3D acc_avr, V3D angvel_avr)
{
  double mean_acc_norm = p_imu->IMU_mean_acc_norm;
  acc_avr = acc_avr * G_m_s2 / mean_acc_norm - imu_prop_state.bias_a;
  angvel_avr -= imu_prop_state.bias_g;

  M3D Exp_f = Exp(angvel_avr, dt);
  /* propogation of IMU attitude */
  imu_prop_state.rot_end = imu_prop_state.rot_end * Exp_f;

  /* Specific acceleration (global frame) of IMU */
  V3D acc_imu = imu_prop_state.rot_end * acc_avr + V3D(imu_prop_state.gravity[0], imu_prop_state.gravity[1], imu_prop_state.gravity[2]);

  /* propogation of IMU */
  imu_prop_state.pos_end = imu_prop_state.pos_end + imu_prop_state.vel_end * dt + 0.5 * acc_imu * dt * dt;

  /* velocity of IMU */
  imu_prop_state.vel_end = imu_prop_state.vel_end + acc_imu * dt;
}

void LIVMapper::imu_prop_callback()
{
  if (p_imu->imu_need_init || !new_imu || !ekf_finish_once)
  {
    return;
  }
  mtx_buffer_imu_prop.lock();
  new_imu = false; // 控制propagate频率和IMU频率一致
  if (imu_prop_enable && !prop_imu_buffer.empty())
  {
    static double last_t_from_lidar_end_time = 0;
    if (state_update_flg)
    {
      imu_propagate = latest_ekf_state;
      // drop all useless imu pkg
      while ((!prop_imu_buffer.empty() && rclcpp::Time(prop_imu_buffer.front().header.stamp).seconds() < latest_ekf_time))
      {
        prop_imu_buffer.pop_front();
      }
      last_t_from_lidar_end_time = 0;
      for (int i = 0; i < prop_imu_buffer.size(); i++)
      {
        double t_from_lidar_end_time = rclcpp::Time(prop_imu_buffer[i].header.stamp).seconds() - latest_ekf_time;
        double dt = t_from_lidar_end_time - last_t_from_lidar_end_time;
        // cout << "prop dt" << dt << ", " << t_from_lidar_end_time << ", " << last_t_from_lidar_end_time << endl;
        V3D acc_imu(prop_imu_buffer[i].linear_acceleration.x, prop_imu_buffer[i].linear_acceleration.y, prop_imu_buffer[i].linear_acceleration.z);
        V3D omg_imu(prop_imu_buffer[i].angular_velocity.x, prop_imu_buffer[i].angular_velocity.y, prop_imu_buffer[i].angular_velocity.z);
        prop_imu_once(imu_propagate, dt, acc_imu, omg_imu);
        last_t_from_lidar_end_time = t_from_lidar_end_time;
      }
      state_update_flg = false;
    }
    else
    {
      V3D acc_imu(newest_imu.linear_acceleration.x, newest_imu.linear_acceleration.y, newest_imu.linear_acceleration.z);
      V3D omg_imu(newest_imu.angular_velocity.x, newest_imu.angular_velocity.y, newest_imu.angular_velocity.z);
      double t_from_lidar_end_time = rclcpp::Time(newest_imu.header.stamp).seconds() - latest_ekf_time;
      double dt = t_from_lidar_end_time - last_t_from_lidar_end_time;
      prop_imu_once(imu_propagate, dt, acc_imu, omg_imu);
      last_t_from_lidar_end_time = t_from_lidar_end_time;
    }

    V3D posi, vel_i;
    Eigen::Quaterniond q;
    posi = imu_propagate.pos_end;
    vel_i = imu_propagate.vel_end;
    q = Eigen::Quaterniond(imu_propagate.rot_end);
    imu_prop_odom.header.frame_id = "world";
    imu_prop_odom.header.stamp = newest_imu.header.stamp;
    imu_prop_odom.pose.pose.position.x = posi.x();
    imu_prop_odom.pose.pose.position.y = posi.y();
    imu_prop_odom.pose.pose.position.z = posi.z();
    imu_prop_odom.pose.pose.orientation.w = q.w();
    imu_prop_odom.pose.pose.orientation.x = q.x();
    imu_prop_odom.pose.pose.orientation.y = q.y();
    imu_prop_odom.pose.pose.orientation.z = q.z();
    imu_prop_odom.twist.twist.linear.x = vel_i.x();
    imu_prop_odom.twist.twist.linear.y = vel_i.y();
    imu_prop_odom.twist.twist.linear.z = vel_i.z();
    pubImuPropOdom->publish(imu_prop_odom);
  }
  mtx_buffer_imu_prop.unlock();
}

void LIVMapper::transformLidar(const Eigen::Matrix3d rot, const Eigen::Vector3d t, const PointCloudXYZI::Ptr &input_cloud, PointCloudXYZI::Ptr &trans_cloud)
{
  PointCloudXYZI().swap(*trans_cloud);
  trans_cloud->reserve(input_cloud->size());
  for (size_t i = 0; i < input_cloud->size(); i++)
  {
    pcl::PointXYZINormal p_c = input_cloud->points[i];
    Eigen::Vector3d p(p_c.x, p_c.y, p_c.z);
    p = (rot * (extR * p + extT) + t);
    PointType pi;
    pi.x = p(0);
    pi.y = p(1);
    pi.z = p(2);
    pi.intensity = p_c.intensity;
    trans_cloud->points.push_back(pi);
  }
}

void LIVMapper::pointBodyToWorld(const PointType &pi, PointType &po)
{
  V3D p_body(pi.x, pi.y, pi.z);
  V3D p_global(_state.rot_end * (extR * p_body + extT) + _state.pos_end);
  po.x = p_global(0);
  po.y = p_global(1);
  po.z = p_global(2);
  po.intensity = pi.intensity;
}

template <typename T>
void LIVMapper::pointBodyToWorld(const Matrix<T, 3, 1> &pi, Matrix<T, 3, 1> &po)
{
  V3D p_body(pi[0], pi[1], pi[2]);
  V3D p_global(_state.rot_end * (extR * p_body + extT) + _state.pos_end);
  po[0] = p_global(0);
  po[1] = p_global(1);
  po[2] = p_global(2);
}

template <typename T>
Matrix<T, 3, 1> LIVMapper::pointBodyToWorld(const Matrix<T, 3, 1> &pi)
{
  V3D p(pi[0], pi[1], pi[2]);
  p = (_state.rot_end * (extR * p + extT) + _state.pos_end);
  Matrix<T, 3, 1> po(p[0], p[1], p[2]);
  return po;
}

void LIVMapper::RGBpointBodyToWorld(PointType const *const pi, PointType *const po)
{
  V3D p_body(pi->x, pi->y, pi->z);
  V3D p_global(_state.rot_end * (extR * p_body + extT) + _state.pos_end);
  po->x = p_global(0);
  po->y = p_global(1);
  po->z = p_global(2);
  po->intensity = pi->intensity;
}

void LIVMapper::standard_pcl_cbk(const sensor_msgs::msg::PointCloud2::ConstPtr &msg)
{
  if (!lidar_en)
    return;
  mtx_buffer.lock();
  
  double cur_head_time = rclcpp::Time(msg->header.stamp).seconds();
  
  // 检查LiDAR数据是否过时
  if (!imu_buffer.empty() && last_timestamp_imu > 0) {
    double lag = last_timestamp_imu - cur_head_time;
    if (lag > 0.5) {
      static int drop_count_std = 0;
      drop_count_std++;
      if (drop_count_std % 10 == 1) {
        RCLCPP_WARN(nh_->get_logger(), "Dropping stale LiDAR frame (lag: %.2fs, total dropped: %d)", lag, drop_count_std);
      }
      mtx_buffer.unlock();
      return;
    }
  }
  
  if (cur_head_time < last_timestamp_lidar)
  {
    RCLCPP_ERROR(nh_->get_logger(), "lidar loop back, clear buffer");
    lid_raw_data_buffer.clear();
  }
  // ROS_INFO("get point cloud at time: %.6f", msg->header.stamp.toSec());
  PointCloudXYZI::Ptr ptr(new PointCloudXYZI());
  p_pre->process(msg, ptr);
  lid_raw_data_buffer.push_back(ptr);
  lid_header_time_buffer.push_back(cur_head_time);
  last_timestamp_lidar = cur_head_time;

  mtx_buffer.unlock();
  sig_buffer.notify_all();
}

void LIVMapper::livox_pcl_cbk(const livox_ros_driver2::msg::CustomMsg::ConstPtr &msg_in)
{
  if (!lidar_en)
    return;
  mtx_buffer.lock();
  livox_ros_driver2::msg::CustomMsg::Ptr msg(new livox_ros_driver2::msg::CustomMsg(*msg_in));
  
  double cur_head_time = rclcpp::Time(msg->header.stamp).seconds();
  
  // 检查LiDAR数据是否过时：如果IMU时间戳比LiDAR header时间早超过0.5秒，
  // 说明处理严重滞后，丢弃旧的LiDAR帧以追赶实时
  if (!imu_buffer.empty() && last_timestamp_imu > 0) {
    double lag = last_timestamp_imu - cur_head_time;
    if (lag > 0.5) {
      static int drop_count = 0;
      drop_count++;
      if (drop_count % 10 == 1) {
        RCLCPP_WARN(nh_->get_logger(), "Dropping stale LiDAR frame (lag: %.2fs, total dropped: %d)", lag, drop_count);
      }
      mtx_buffer.unlock();
      return;
    }
  }
  
  if (abs(last_timestamp_imu - cur_head_time) > 1.0 && !imu_buffer.empty())
  {
    double timediff_imu_wrt_lidar = last_timestamp_imu - cur_head_time;
    printf("\033[95mSelf sync IMU and LiDAR, HARD time lag is %.10lf \n\033[0m", timediff_imu_wrt_lidar - 0.100);
  }

  RCLCPP_INFO(nh_->get_logger(), "Get LiDAR, its header time: %.6f", cur_head_time);
  if (cur_head_time < last_timestamp_lidar)
  {
    RCLCPP_ERROR(nh_->get_logger(), "lidar loop back, clear buffer");
    lid_raw_data_buffer.clear();
  }
  // ROS_INFO("get point cloud at time: %.6f", msg->header.stamp.toSec());
  PointCloudXYZI::Ptr ptr(new PointCloudXYZI());
  p_pre->process(msg, ptr);

  if (!ptr || ptr->empty())
  {
    RCLCPP_ERROR(nh_->get_logger(), "Received an empty point cloud");
    mtx_buffer.unlock();
    return;
  }

  lid_raw_data_buffer.push_back(ptr);
  lid_header_time_buffer.push_back(cur_head_time);
  last_timestamp_lidar = cur_head_time;

  mtx_buffer.unlock();
  sig_buffer.notify_all();
}

void LIVMapper::imu_cbk(const sensor_msgs::msg::Imu::ConstPtr &msg_in)
{
  if (!imu_en)
    return;

  if (last_timestamp_lidar < 0.0)
    return;
  // ROS_INFO("get imu at time: %.6f", msg_in->header.stamp.toSec());
  sensor_msgs::msg::Imu::Ptr msg(new sensor_msgs::msg::Imu(*msg_in));
  msg->header.stamp = rclcpp::Time(rclcpp::Time(msg->header.stamp).nanoseconds() - (int64_t)(imu_time_offset * 1e9));
  double timestamp = rclcpp::Time(msg->header.stamp).seconds();

  // RCLCPP_INFO(nh_->get_logger(), "%f - %f, diff %f", last_timestamp_lidar, timestamp, last_timestamp_lidar - last_timestamp_imu);
  if (fabs(last_timestamp_lidar - timestamp) > 0.5 && (!ros_driver_fix_en))
  {
    RCLCPP_WARN(nh_->get_logger(), "IMU and LiDAR not synced! delta time: %lf .\n", last_timestamp_lidar - timestamp);
  }

  if (ros_driver_fix_en)
  {
    // 等待足够的 LiDAR 帧数后再初始化偏移量，确保数据稳定
    static int lidar_frame_count_for_offset = 0;
    if (!ros_driver_offset_initialized_ && last_timestamp_lidar > 0.0) {
      lidar_frame_count_for_offset++;
      
      // 等待至少5帧 LiDAR 数据后再初始化，确保时间戳稳定
      if (lidar_frame_count_for_offset >= 5) {
        ros_driver_time_offset_fix_ = std::round(last_timestamp_lidar - timestamp);
        ros_driver_offset_initialized_ = true;
        RCLCPP_INFO(nh_->get_logger(), 
          "[ROS_DRIVER_FIX] Unified time offset initialized: %.0f seconds (IMU=%.3f, LiDAR=%.3f)", 
          ros_driver_time_offset_fix_, timestamp, last_timestamp_lidar);
      }
    }
    
    if (ros_driver_offset_initialized_) {
      timestamp += ros_driver_time_offset_fix_;
    }
  }
  msg->header.stamp = rclcpp::Time((int64_t)(timestamp * 1e9));

  mtx_buffer.lock();

  if (last_timestamp_imu > 0.0 && timestamp < last_timestamp_imu)
  {
    mtx_buffer.unlock();
    sig_buffer.notify_all();
    RCLCPP_ERROR(nh_->get_logger(), "imu loop back, offset: %lf \n", last_timestamp_imu - timestamp);
    return;
  }

  // if (last_timestamp_imu > 0.0 && timestamp > last_timestamp_imu + 0.2)
  // {

  //   ROS_WARN("imu time stamp Jumps %0.4lf seconds \n", timestamp - last_timestamp_imu);
  //   mtx_buffer.unlock();
  //   sig_buffer.notify_all();
  //   return;
  // }

  last_timestamp_imu = timestamp;

  imu_buffer.push_back(msg);
  // cout<<"got imu: "<<timestamp<<" imu size "<<imu_buffer.size()<<endl;
  mtx_buffer.unlock();
  if (imu_prop_enable)
  {
    mtx_buffer_imu_prop.lock();
    if (imu_prop_enable && !p_imu->imu_need_init)
    {
      prop_imu_buffer.push_back(*msg);
    }
    newest_imu = *msg;
    new_imu = true;
    mtx_buffer_imu_prop.unlock();
  }
  sig_buffer.notify_all();
}

cv::Mat LIVMapper::getImageFromMsg(const sensor_msgs::msg::Image::ConstPtr &img_msg)
{
  cv::Mat img;
  img = cv_bridge::toCvCopy(img_msg, "bgr8")->image;
  return img;
}

// static int i = 0;
void LIVMapper::img_cbk(const sensor_msgs::msg::Image::ConstPtr &msg_in)
{
  if (!img_en)
    return;
  sensor_msgs::msg::Image::Ptr msg(new sensor_msgs::msg::Image(*msg_in));
  // if ((abs(msg->header.stamp.toSec() - last_timestamp_img) > 0.2 && last_timestamp_img > 0) || sync_jump_flag)
  // {
  //   ROS_WARN("img jumps %.3f\n", msg->header.stamp.toSec() - last_timestamp_img);
  //   sync_jump_flag = true;
  //   msg->header.stamp = ros::Time().fromSec(last_timestamp_img + 0.1);
  // }

  // Hiliti2022 40Hz
  // if (hilti_en)
  // {
  //   i++;
  //   if (i % 4 != 0) return;
  // }
  // double msg_header_time =  msg->header.stamp.toSec();
  double msg_header_time = rclcpp::Time(msg->header.stamp).seconds() + img_time_offset;
  
  // 应用 ros_driver_bug_fix 的时间戳偏移量（与 IMU 保持一致）
  if (ros_driver_fix_en && ros_driver_offset_initialized_)
  {
    msg_header_time += ros_driver_time_offset_fix_;
  }
  
  if (abs(msg_header_time - last_timestamp_img) < 0.001)
    return;
  RCLCPP_INFO(nh_->get_logger(), "Get image, its header time: %.6f", msg_header_time);
  if (last_timestamp_lidar < 0)
    return;

  if (msg_header_time < last_timestamp_img)
  {
    RCLCPP_ERROR(nh_->get_logger(), "image loop back. \n");
    return;
  }

  mtx_buffer.lock();

  double img_time_correct = msg_header_time; // last_timestamp_lidar + 0.105;

  if (img_time_correct - last_timestamp_img < 0.02)
  {
    RCLCPP_WARN(nh_->get_logger(), "Image need Jumps: %.6f", img_time_correct);
    mtx_buffer.unlock();
    sig_buffer.notify_all();
    return;
  }

  cv::Mat img_cur = getImageFromMsg(msg);
  img_buffer.push_back(img_cur);
  img_time_buffer.push_back(img_time_correct);

  // ROS_INFO("Correct Image time: %.6f", img_time_correct);

  last_timestamp_img = img_time_correct;
  // cv::imshow("img", img);
  // cv::waitKey(1);
  // cout<<"last_timestamp_img:::"<<last_timestamp_img<<endl;
  mtx_buffer.unlock();
  sig_buffer.notify_all();
}



// 压缩图像回调函数 - 支持 /camera/image_color/compressed
void LIVMapper::compressed_img_cbk(const sensor_msgs::msg::CompressedImage::ConstPtr &msg_in)
{
  if (!img_en)
    return;
  
  double msg_header_time = rclcpp::Time(msg_in->header.stamp).seconds() + img_time_offset;
  
  // 应用 ros_driver_bug_fix 的时间戳偏移量（与 IMU 保持一致）
  if (ros_driver_fix_en && ros_driver_offset_initialized_)
  {
    msg_header_time += ros_driver_time_offset_fix_;
  }
  
  // 防止重复帧
  if (abs(msg_header_time - last_timestamp_img) < 0.001)
    return;
  
  RCLCPP_INFO_THROTTLE(nh_->get_logger(), *nh_->get_clock(), 1000,
                       "Get compressed image, its header time: %.6f", msg_header_time);
  
  if (last_timestamp_lidar < 0)
    return;

  if (msg_header_time < last_timestamp_img)
  {
    RCLCPP_ERROR(nh_->get_logger(), "compressed image loop back.");
    return;
  }

  mtx_buffer.lock();

  double img_time_correct = msg_header_time;

  if (img_time_correct - last_timestamp_img < 0.02)
  {
    RCLCPP_WARN(nh_->get_logger(), "Compressed Image need Jumps: %.6f", img_time_correct);
    mtx_buffer.unlock();
    sig_buffer.notify_all();
    return;
  }

  // 【防护层1】主动清理过时图像帧，防止VIO处理慢时数据堆积
  const double max_image_delay = 0.5;  // 最大允许延迟0.5秒
  while (!img_time_buffer.empty() && (img_time_correct - img_time_buffer.front() > max_image_delay))
  {
    img_buffer.pop_front();
    img_time_buffer.pop_front();
    RCLCPP_WARN(nh_->get_logger(), "[IMG-DROP] Dropped stale image frame (delay > %.2fs)", max_image_delay);
  }

  try {
    cv::Mat img_cur = cv::imdecode(cv::Mat(msg_in->data), cv::IMREAD_COLOR);
    
    if (img_cur.empty()) {
      RCLCPP_ERROR(nh_->get_logger(), "Failed to decode compressed image");
      mtx_buffer.unlock();
      sig_buffer.notify_all();
      return;
    }
    
    img_buffer.push_back(img_cur);
    img_time_buffer.push_back(img_time_correct);
    
    last_timestamp_img = img_time_correct;
  } catch (cv::Exception& e) {
    RCLCPP_ERROR(nh_->get_logger(), "OpenCV exception in compressed_img_cbk: %s", e.what());
  }

  mtx_buffer.unlock();
  sig_buffer.notify_all();
}

bool LIVMapper::sync_packages(LidarMeasureGroup &meas)
{
  if (lid_raw_data_buffer.empty() && lidar_en)
    return false;
  if (img_buffer.empty() && img_en)
    return false;
  if (imu_buffer.empty() && imu_en)
    return false;

  switch (slam_mode_)
  {
  case ONLY_LIO:
  {
    if (meas.last_lio_update_time < 0.0)
      meas.last_lio_update_time = lid_header_time_buffer.front();
    if (!lidar_pushed)
    {
      // If not push the lidar into measurement data buffer
      meas.lidar = lid_raw_data_buffer.front(); // push the first lidar topic
      if (meas.lidar->points.size() <= 1)
        return false;

      meas.lidar_frame_beg_time = lid_header_time_buffer.front();                                                 // generate lidar_frame_beg_time
      meas.lidar_frame_end_time = meas.lidar_frame_beg_time + meas.lidar->points.back().curvature / double(1000); // calc lidar scan end time
      meas.pcl_proc_cur = meas.lidar;
      lidar_pushed = true; // flag
    }

    if (imu_en && last_timestamp_imu < meas.lidar_frame_end_time)
    { // waiting imu message needs to be
      // larger than _lidar_frame_end_time,
      // make sure complete propagate.
      // ROS_ERROR("out sync");
      return false;
    }

    struct MeasureGroup m; // standard method to keep imu message.

    m.imu.clear();
    m.lio_time = meas.lidar_frame_end_time;
    mtx_buffer.lock();
    while (!imu_buffer.empty())
    {
      if (rclcpp::Time(imu_buffer.front()->header.stamp).seconds() > meas.lidar_frame_end_time)
        break;
      m.imu.push_back(imu_buffer.front());
      imu_buffer.pop_front();
    }
    lid_raw_data_buffer.pop_front();
    lid_header_time_buffer.pop_front();
    mtx_buffer.unlock();
    sig_buffer.notify_all();

    meas.lio_vio_flg = LIO; // process lidar topic, so timestamp should be lidar scan end.
    meas.measures.push_back(m);
    // ROS_INFO("ONlY HAS LiDAR and IMU, NO IMAGE!");
    lidar_pushed = false; // sync one whole lidar scan.
    return true;

    break;
  }

  case LIVO:
  {
    /*** For LIVO mode, the time of LIO update is set to be the same as VIO, LIO
     * first than VIO imediatly ***/
    EKF_STATE last_lio_vio_flg = meas.lio_vio_flg;
    // double t0 = omp_get_wtime();
    switch (last_lio_vio_flg)
    {
    // double img_capture_time = meas.lidar_frame_beg_time + exposure_time_init;
    case WAIT:
    case VIO:
    {
      // printf("!!! meas.lio_vio_flg: %d \n", meas.lio_vio_flg);
      double img_capture_time = img_time_buffer.front() + exposure_time_init;
      /*** has img topic, but img topic timestamp larger than lidar end time,
       * process lidar topic. After LIO update, the meas.lidar_frame_end_time
       * will be refresh. ***/
      if (meas.last_lio_update_time < 0.0)
        meas.last_lio_update_time = lid_header_time_buffer.front();
      // printf("[ Data Cut ] wait \n");
      // printf("[ Data Cut ] last_lio_update_time: %lf \n",
      // meas.last_lio_update_time);

      double lid_newest_time = lid_header_time_buffer.back() + lid_raw_data_buffer.back()->points.back().curvature / double(1000);
      double imu_newest_time = rclcpp::Time(imu_buffer.back()->header.stamp).seconds();

      // 【防护层2】检查图像是否过时（与最新LiDAR时间差过大）
      double img_to_lidar_delay = lid_newest_time - img_capture_time;
      const double max_sync_delay = 0.6;  // 最大同步延迟0.6秒
      if (img_to_lidar_delay > max_sync_delay)
      {
        img_buffer.pop_front();
        img_time_buffer.pop_front();
        RCLCPP_WARN(nh_->get_logger(), "[SYNC-DROP] Image too old (%.3fs behind LiDAR), dropped!", img_to_lidar_delay);
        return false;
      }

      if (img_capture_time < meas.last_lio_update_time + 0.00001)
      {
        img_buffer.pop_front();
        img_time_buffer.pop_front();
        RCLCPP_ERROR(nh_->get_logger(), "[ Data Cut ] Throw one image frame! \n");
        return false;
      }

      if (img_capture_time > lid_newest_time || img_capture_time > imu_newest_time)
      {
        // ROS_ERROR("lost first camera frame");
        // printf("img_capture_time, lid_newest_time, imu_newest_time: %lf , %lf
        // , %lf \n", img_capture_time, lid_newest_time, imu_newest_time);
        return false;
      }

      struct MeasureGroup m;

      // printf("[ Data Cut ] LIO \n");
      // printf("[ Data Cut ] img_capture_time: %lf \n", img_capture_time);
      m.imu.clear();
      m.lio_time = img_capture_time;
      mtx_buffer.lock();
      while (!imu_buffer.empty())
      {
        if (rclcpp::Time(imu_buffer.front()->header.stamp).seconds() > m.lio_time)
          break;

        if (rclcpp::Time(imu_buffer.front()->header.stamp).seconds() > meas.last_lio_update_time)
          m.imu.push_back(imu_buffer.front());

        imu_buffer.pop_front();
        // printf("[ Data Cut ] imu time: %lf \n",
        // imu_buffer.front()->header.stamp.toSec());
      }
      mtx_buffer.unlock();
      sig_buffer.notify_all();

      *(meas.pcl_proc_cur) = *(meas.pcl_proc_next);
      PointCloudXYZI().swap(*meas.pcl_proc_next);

      int lid_frame_num = lid_raw_data_buffer.size();
      int max_size = meas.pcl_proc_cur->size() + 24000 * lid_frame_num;
      meas.pcl_proc_cur->reserve(max_size);
      meas.pcl_proc_next->reserve(max_size);
      // deque<PointCloudXYZI::Ptr> lidar_buffer_tmp;

      while (!lid_raw_data_buffer.empty())
      {
        if (lid_header_time_buffer.front() > img_capture_time)
          break;
        auto pcl(lid_raw_data_buffer.front()->points);
        double frame_header_time(lid_header_time_buffer.front());
        float max_offs_time_ms = (m.lio_time - frame_header_time) * 1000.0f;

        for (int i = 0; i < pcl.size(); i++)
        {
          auto pt = pcl[i];
          if (pcl[i].curvature < max_offs_time_ms)
          {
            pt.curvature += (frame_header_time - meas.last_lio_update_time) * 1000.0f;
            meas.pcl_proc_cur->points.push_back(pt);
          }
          else
          {
            pt.curvature += (frame_header_time - m.lio_time) * 1000.0f;
            meas.pcl_proc_next->points.push_back(pt);
          }
        }
        lid_raw_data_buffer.pop_front();
        lid_header_time_buffer.pop_front();
      }

      meas.measures.push_back(m);
      meas.lio_vio_flg = LIO;
      // meas.last_lio_update_time = m.lio_time;
      // printf("!!! meas.lio_vio_flg: %d \n", meas.lio_vio_flg);
      // printf("[ Data Cut ] pcl_proc_cur number: %d \n", meas.pcl_proc_cur
      // ->points.size()); printf("[ Data Cut ] LIO process time: %lf \n",
      // omp_get_wtime() - t0);
      return true;
    }

    case LIO:
    {
      double img_capture_time = img_time_buffer.front() + exposure_time_init;
      meas.lio_vio_flg = VIO;
      // printf("[ Data Cut ] VIO \n");
      meas.measures.clear();
      double imu_time = rclcpp::Time(imu_buffer.front()->header.stamp).seconds();

      struct MeasureGroup m;
      m.vio_time = img_capture_time;
      m.lio_time = meas.last_lio_update_time;
      m.img = img_buffer.front();
      mtx_buffer.lock();
      // while ((!imu_buffer.empty() && (imu_time < img_capture_time)))
      // {
      //   imu_time = imu_buffer.front()->header.stamp.toSec();
      //   if (imu_time > img_capture_time) break;
      //   m.imu.push_back(imu_buffer.front());
      //   imu_buffer.pop_front();
      //   printf("[ Data Cut ] imu time: %lf \n",
      //   imu_buffer.front()->header.stamp.toSec());
      // }
      img_buffer.pop_front();
      img_time_buffer.pop_front();
      mtx_buffer.unlock();
      sig_buffer.notify_all();
      meas.measures.push_back(m);
      lidar_pushed = false; // after VIO update, the _lidar_frame_end_time will be refresh.
      // printf("[ Data Cut ] VIO process time: %lf \n", omp_get_wtime() - t0);
      return true;
    }

    default:
    {
      // printf("!! WRONG EKF STATE !!");
      return false;
    }
      // return false;
    }
    break;
  }

  case ONLY_LO:
  {
    if (!lidar_pushed)
    {
      // If not in lidar scan, need to generate new meas
      if (lid_raw_data_buffer.empty())
        return false;
      meas.lidar = lid_raw_data_buffer.front();                                                                   // push the first lidar topic
      meas.lidar_frame_beg_time = lid_header_time_buffer.front();                                                 // generate lidar_beg_time
      meas.lidar_frame_end_time = meas.lidar_frame_beg_time + meas.lidar->points.back().curvature / double(1000); // calc lidar scan end time
      lidar_pushed = true;
    }
    struct MeasureGroup m; // standard method to keep imu message.
    m.lio_time = meas.lidar_frame_end_time;
    mtx_buffer.lock();
    lid_raw_data_buffer.pop_front();
    lid_header_time_buffer.pop_front();
    mtx_buffer.unlock();
    sig_buffer.notify_all();
    lidar_pushed = false;  // sync one whole lidar scan.
    meas.lio_vio_flg = LO; // process lidar topic, so timestamp should be lidar scan end.
    meas.measures.push_back(m);
    return true;
    break;
  }

  default:
  {
    printf("!! WRONG SLAM TYPE !!");
    return false;
  }
  }
  RCLCPP_ERROR(nh_->get_logger(), "out sync");
}

void LIVMapper::publish_img_rgb(const image_transport::Publisher &pubImage, VIOManagerPtr vio_manager)
{
  cv::Mat img_rgb = vio_manager->img_cp;
  cv_bridge::CvImage out_msg;
  out_msg.header.stamp = nh_->now();
  // out_msg.header.frame_id = "camera_init";
  out_msg.encoding = sensor_msgs::image_encodings::BGR8;
  out_msg.image = img_rgb;
  pubImage.publish(out_msg.toImageMsg());
}

void LIVMapper::publish_frame_world(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr &pubLaserCloudFullRes, VIOManagerPtr vio_manager)
{
  if (pcl_w_wait_pub->empty())
    return;
  PointCloudXYZRGB::Ptr laserCloudWorldRGB(new PointCloudXYZRGB());
  if (img_en)
  {
    static int pub_num = 1;
    *pcl_wait_pub += *pcl_w_wait_pub;
    if (pub_num == pub_scan_num)
    {
      pub_num = 1;
      size_t size = pcl_wait_pub->points.size();
      laserCloudWorldRGB->reserve(size);
      // double inv_expo = _state.inv_expo_time;
      cv::Mat img_rgb = vio_manager->img_rgb;
      for (size_t i = 0; i < size; i++)
      {
        PointTypeRGB pointRGB;
        pointRGB.x = pcl_wait_pub->points[i].x;
        pointRGB.y = pcl_wait_pub->points[i].y;
        pointRGB.z = pcl_wait_pub->points[i].z;

        V3D p_w(pcl_wait_pub->points[i].x, pcl_wait_pub->points[i].y, pcl_wait_pub->points[i].z);
        V3D pf(vio_manager->new_frame_->w2f(p_w));
        if (pf[2] < 0)
          continue;
        V2D pc(vio_manager->new_frame_->w2c(p_w));

        if (vio_manager->new_frame_->cam_->isInFrame(pc.cast<int>(), 3)) // 100
        {
          V3F pixel = vio_manager->getInterpolatedPixel(img_rgb, pc);
          pointRGB.r = pixel[2];
          pointRGB.g = pixel[1];
          pointRGB.b = pixel[0];
          // pointRGB.r = pixel[2] * inv_expo; pointRGB.g = pixel[1] * inv_expo; pointRGB.b = pixel[0] * inv_expo;
          // if (pointRGB.r > 255) pointRGB.r = 255;
          // else if (pointRGB.r < 0) pointRGB.r = 0;
          // if (pointRGB.g > 255) pointRGB.g = 255;
          // else if (pointRGB.g < 0) pointRGB.g = 0;
          // if (pointRGB.b > 255) pointRGB.b = 255;
          // else if (pointRGB.b < 0) pointRGB.b = 0;
          if (pf.norm() > blind_rgb_points)
            laserCloudWorldRGB->push_back(pointRGB);
        }
      }
    }
    else
    {
      pub_num++;
    }
  }

  /*** Publish Frame ***/
  sensor_msgs::msg::PointCloud2 laserCloudmsg;
  if (img_en)
  {
    // cout << "RGB pointcloud size: " << laserCloudWorldRGB->size() << endl;
    pcl::toROSMsg(*laserCloudWorldRGB, laserCloudmsg);
  }
  else
  {
    pcl::toROSMsg(*pcl_w_wait_pub, laserCloudmsg);
  }
  laserCloudmsg.header.stamp = nh_->now(); //.fromSec(last_timestamp_lidar);
  laserCloudmsg.header.frame_id = "lidar_odom";
  pubLaserCloudFullRes->publish(laserCloudmsg);

  /**************** save map ****************/
  /* 1. make sure you have enough memories
  /* 2. noted that pcd save will influence the real-time performences **/
  if (pcd_save_en)
  {
    int size = feats_undistort->points.size();
    PointCloudXYZI::Ptr laserCloudWorld(new PointCloudXYZI(size, 1));
    static int scan_wait_num = 0;

    if (img_en)
    {
      *pcl_wait_save += *laserCloudWorldRGB;
    }
    else
    {
      *pcl_wait_save_intensity += *pcl_w_wait_pub;
    }
    scan_wait_num++;

    if ((pcl_wait_save->size() > 0 || pcl_wait_save_intensity->size() > 0) && pcd_save_interval > 0 && scan_wait_num >= pcd_save_interval)
    {
      pcd_index++;
      string all_points_dir(string(string(ROOT_DIR) + "Log/PCD/") + to_string(pcd_index) + string(".pcd"));
      pcl::PCDWriter pcd_writer;
      if (pcd_save_en)
      {
        cout << "current scan saved to /PCD/" << all_points_dir << endl;
        if (img_en)
        {
          pcd_writer.writeBinary(all_points_dir, *pcl_wait_save); // pcl::io::savePCDFileASCII(all_points_dir, *pcl_wait_save);
          PointCloudXYZRGB().swap(*pcl_wait_save);
        }
        else
        {
          pcd_writer.writeBinary(all_points_dir, *pcl_wait_save_intensity);
          PointCloudXYZI().swap(*pcl_wait_save_intensity);
        }
        Eigen::Quaterniond q(_state.rot_end);
        fout_pcd_pos << _state.pos_end[0] << " " << _state.pos_end[1] << " " << _state.pos_end[2] << " " << q.w() << " " << q.x() << " " << q.y()
                     << " " << q.z() << " " << endl;
        scan_wait_num = 0;
      }
    }
  }
  if (laserCloudWorldRGB->size() > 0)
    PointCloudXYZI().swap(*pcl_wait_pub);
  PointCloudXYZI().swap(*pcl_w_wait_pub);
}

void LIVMapper::publish_visual_sub_map(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr &pubSubVisualMap)
{
  PointCloudXYZI::Ptr laserCloudFullRes(visual_sub_map);
  int size = laserCloudFullRes->points.size();
  if (size == 0)
    return;
  PointCloudXYZI::Ptr sub_pcl_visual_map_pub(new PointCloudXYZI());
  *sub_pcl_visual_map_pub = *laserCloudFullRes;
  if (1)
  {
    sensor_msgs::msg::PointCloud2 laserCloudmsg;
    pcl::toROSMsg(*sub_pcl_visual_map_pub, laserCloudmsg);
    laserCloudmsg.header.stamp = nh_->now();
    laserCloudmsg.header.frame_id = "lidar_odom";
    pubSubVisualMap->publish(laserCloudmsg);
  }
}

void LIVMapper::publish_effect_world(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr &pubLaserCloudEffect, const std::vector<PointToPlane> &ptpl_list)
{
  int effect_feat_num = ptpl_list.size();
  PointCloudXYZI::Ptr laserCloudWorld(new PointCloudXYZI(effect_feat_num, 1));
  for (int i = 0; i < effect_feat_num; i++)
  {
    laserCloudWorld->points[i].x = ptpl_list[i].point_w_[0];
    laserCloudWorld->points[i].y = ptpl_list[i].point_w_[1];
    laserCloudWorld->points[i].z = ptpl_list[i].point_w_[2];
  }
  sensor_msgs::msg::PointCloud2 laserCloudFullRes3;
  pcl::toROSMsg(*laserCloudWorld, laserCloudFullRes3);
  laserCloudFullRes3.header.stamp = nh_->now();
  laserCloudFullRes3.header.frame_id = "lidar_odom";
  pubLaserCloudEffect->publish(laserCloudFullRes3);
}

template <typename T>
void LIVMapper::set_posestamp(T &out)
{
  out.position.x = _state.pos_end(0);
  out.position.y = _state.pos_end(1);
  out.position.z = _state.pos_end(2);
  out.orientation.x = geoQuat.x;
  out.orientation.y = geoQuat.y;
  out.orientation.z = geoQuat.z;
  out.orientation.w = geoQuat.w;
}

void LIVMapper::publish_odometry(const rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr &pubOdomAftMapped)
{
  odomAftMapped.header.frame_id = "lidar_odom";
  odomAftMapped.child_frame_id = "base_link";
  odomAftMapped.header.stamp = nh_->now(); //.ros::Time()fromSec(last_timestamp_lidar);
  set_posestamp(odomAftMapped.pose.pose);

  // 电梯模式：跳过 TF 发布，防止 IMU z轴积分导致里程计漂移
  if (!elevator_mode_) {
    static tf2_ros::TransformBroadcaster br(*nh_);
    tf2::Transform transform;
    tf2::Quaternion q;
    transform.setOrigin(tf2::Vector3(_state.pos_end(0), _state.pos_end(1), _state.pos_end(2)));
    q.setW(geoQuat.w);
    q.setX(geoQuat.x);
    q.setY(geoQuat.y);
    q.setZ(geoQuat.z);
    transform.setRotation(q);
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = odomAftMapped.header.stamp;
    t.header.frame_id = "lidar_odom";
    t.child_frame_id = "base_link";
    tf2::toMsg(transform, t.transform);
    br.sendTransform(t);
  }

  // Odometry 消息仍然发布，仅 TF 被禁用
  pubOdomAftMapped->publish(odomAftMapped);
}

void LIVMapper::publish_mavros(const rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr &mavros_pose_publisher)
{
  msg_body_pose.header.stamp = nh_->now();
  msg_body_pose.header.frame_id = "lidar_odom";
  set_posestamp(msg_body_pose.pose);
  mavros_pose_publisher->publish(msg_body_pose);
}

void LIVMapper::publish_path(const rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPath)
{
  set_posestamp(msg_body_pose.pose);
  msg_body_pose.header.stamp = nh_->now();
  msg_body_pose.header.frame_id = "lidar_odom";
  path.poses.push_back(msg_body_pose);
  pubPath->publish(path);
}

void LIVMapper::initElevatorModeService()
{
  elevator_mode_service_ = nh_->create_service<std_srvs::srv::SetBool>(
    "/livo2/set_elevator_mode",
    [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
           std::shared_ptr<std_srvs::srv::SetBool::Response> response) {
      elevator_mode_ = request->data;
      response->success = true;
      if (elevator_mode_) {
        response->message = "电梯模式已启用：LIVO2 TF发布已禁用";
        RCLCPP_WARN(nh_->get_logger(), "[电梯模式] 已启用 - TF lidar_odom->base_link 发布已暂停");
      } else {
        response->message = "电梯模式已禁用：LIVO2 TF发布已恢复";
        RCLCPP_WARN(nh_->get_logger(), "[电梯模式] 已禁用 - TF lidar_odom->base_link 发布已恢复");
      }
    });
  RCLCPP_INFO(nh_->get_logger(), "电梯模式服务已创建: /livo2/set_elevator_mode");
  
  // 重置位姿订阅
  reset_pose_sub_ = nh_->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "/livo2/reset_pose", 10,
    std::bind(&LIVMapper::resetPoseCallback, this, std::placeholders::_1));
  RCLCPP_INFO(nh_->get_logger(), "重置位姿订阅已创建: /livo2/reset_pose");
}

void LIVMapper::resetPoseCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
{
  RCLCPP_WARN(nh_->get_logger(), "[位姿重置] 收到重置请求: x=%.3f, y=%.3f",
              msg->pose.pose.position.x, msg->pose.pose.position.y);
  
  // 提取位置
  _state.pos_end(0) = msg->pose.pose.position.x;
  _state.pos_end(1) = msg->pose.pose.position.y;
  _state.pos_end(2) = 0.0;  // z 设为 0
  
  // 提取方向（从四元数转换）
  tf2::Quaternion q(
    msg->pose.pose.orientation.x,
    msg->pose.pose.orientation.y,
    msg->pose.pose.orientation.z,
    msg->pose.pose.orientation.w);
  tf2::Matrix3x3 m(q);
  double roll, pitch, yaw;
  m.getRPY(roll, pitch, yaw);
  
  // 设置旋转矩阵
  Eigen::AngleAxisd rollAngle(0.0, Eigen::Vector3d::UnitX());
  Eigen::AngleAxisd pitchAngle(0.0, Eigen::Vector3d::UnitY());
  Eigen::AngleAxisd yawAngle(yaw, Eigen::Vector3d::UnitZ());
  _state.rot_end = (yawAngle * pitchAngle * rollAngle).toRotationMatrix();
  
  // 重置速度
  _state.vel_end = Eigen::Vector3d::Zero();
  
  // 同步重置所有相关状态，防止被 LIO/VIO 更新覆盖
  // 1. voxelmap_manager 的状态 (重要: 先清空地图)
  voxelmap_manager->reset(); // 清空 Voxel Map 和 LRU
  if (vio_manager) vio_manager->reset(); // <--- 新增：清空 VIO 状态
  
  voxelmap_manager->state_.pos_end = _state.pos_end;
  voxelmap_manager->state_.rot_end = _state.rot_end;
  voxelmap_manager->state_.vel_end = _state.vel_end;
  voxelmap_manager->state_.cov = MD(DIM_STATE, DIM_STATE)::Identity() * 0.01; // <--- 新增：重置 VoxelMapManager 协方差
  
  // 2. state_propagat (LIO/VIO 共享的传播状态)
  state_propagat.pos_end = _state.pos_end;
  state_propagat.rot_end = _state.rot_end;
  state_propagat.vel_end = _state.vel_end;
  state_propagat.cov = MD(DIM_STATE, DIM_STATE)::Identity() * 0.01; // 重置协方差

  // 3. latest_ekf_state (IMU 传播使用的最新状态)

  latest_ekf_state.pos_end = _state.pos_end;
  latest_ekf_state.rot_end = _state.rot_end;
  latest_ekf_state.vel_end = _state.vel_end;
  
  // 4. imu_propagate (IMU 传播状态)
  imu_propagate.pos_end = _state.pos_end;
  imu_propagate.rot_end = _state.rot_end;
  imu_propagate.vel_end = _state.vel_end;

  // 5. 清空 IMU 缓冲区，防止旧数据积分导致漂移
  mtx_buffer_imu_prop.lock(); // 加锁保护
  prop_imu_buffer.clear();
  mtx_buffer_imu_prop.unlock();
  
  // 6. 清空所有原始传感器数据缓冲区，防止系统处理滞后的旧数据
  mtx_buffer.lock();
  lid_raw_data_buffer.clear();
  lid_header_time_buffer.clear();
  imu_buffer.clear();
  img_buffer.clear();
  img_time_buffer.clear();
  
  // 清空当前正在构架的测量组
  LidarMeasures.measures.clear();
  LidarMeasures.lidar->clear();
  LidarMeasures.pcl_proc_cur->clear();
  LidarMeasures.pcl_proc_next->clear();
  LidarMeasures.lio_vio_flg = WAIT;
  LidarMeasures.lidar_frame_beg_time = 0.0;
  LidarMeasures.lidar_frame_end_time = 0.0;
  mtx_buffer.unlock();
  
  // 更新四元数用于发布
  Eigen::Quaterniond q_new(_state.rot_end);
  geoQuat.w = q_new.w();
  geoQuat.x = q_new.x();
  geoQuat.y = q_new.y();
  geoQuat.z = q_new.z();
  
  RCLCPP_WARN(nh_->get_logger(), "[位姿重置] LIVO2 状态已彻底重置: pos=[%.3f, %.3f, 0], yaw=%.3f rad (Map Cleared, Buffers Cleared)",
              _state.pos_end(0), _state.pos_end(1), yaw);
}