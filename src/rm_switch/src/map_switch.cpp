#include "rm_switch/map_switch.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <chrono>

namespace map_switch {

MapSwitchNode::MapSwitchNode(const rclcpp::NodeOptions &options)
    : Node("map_switch_node", options) {
  
  // 加载参数
  current_floor_ = this->declare_parameter("current_floor", std::string("A"));
  target_floor_ = this->declare_parameter("target_floor", std::string("B"));
  service_timeout_sec_ = this->declare_parameter("service_timeout_sec", 10.0);
  map_frame_id_ = this->declare_parameter("map_frame_id", std::string("map"));

  // 加载楼层配置
  loadFloorConfig("floor_A", floor_a_);
  loadFloorConfig("floor_B", floor_b_);

  // 订阅切换触发话题
  switch_sub_ = this->create_subscription<std_msgs::msg::String>(
      "/agent/switch", 10,
      std::bind(&MapSwitchNode::switchTriggerCallback, this, std::placeholders::_1));

  // 发布初始位姿
  initial_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/initialpose", 10);
  
  // 发布 PCD 路径（供外部节点使用）
  pcd_path_pub_ = this->create_publisher<std_msgs::msg::String>(
      "/map_switch/pcd_path", rclcpp::QoS(1).transient_local().reliable());

  // 创建服务客户端
  nav2_map_client_ = this->create_client<nav2_msgs::srv::LoadMap>("/map_server/load_map");
    clear_global_costmap_client_ = this->create_client<nav2_msgs::srv::ClearEntireCostmap>(
      "/global_costmap/clear_entirely_global_costmap");
    clear_local_costmap_client_ = this->create_client<nav2_msgs::srv::ClearEntireCostmap>(
      "/local_costmap/clear_entirely_local_costmap");

  RCLCPP_INFO(this->get_logger(), "MapSwitchNode 已启动");
  RCLCPP_INFO(this->get_logger(), "监听话题: /agent/switch");
  RCLCPP_INFO(this->get_logger(), "当前楼层: %s, 目标楼层: %s", current_floor_.c_str(), target_floor_.c_str());
}

void MapSwitchNode::loadFloorConfig(const std::string &floor_name, FloorConfig &config) {
  config.yaml_path = this->declare_parameter(floor_name + ".yaml", std::string(""));
  config.pcd_path = this->declare_parameter(floor_name + ".pcd", std::string(""));
  
  std::vector<double> init_pose = this->declare_parameter(
      floor_name + ".init_pose", std::vector<double>{0.0, 0.0, 0.0});
  
  if (init_pose.size() >= 3) {
    config.init_x = init_pose[0];
    config.init_y = init_pose[1];
    config.init_yaw = init_pose[2];
  } else {
    config.init_x = config.init_y = config.init_yaw = 0.0;
  }
  
  RCLCPP_INFO(this->get_logger(), "%s: yaml=%s, pcd=%s, pose=[%.2f, %.2f, %.2f]",
              floor_name.c_str(), config.yaml_path.c_str(), config.pcd_path.c_str(),
              config.init_x, config.init_y, config.init_yaw);
}

void MapSwitchNode::switchTriggerCallback(const std_msgs::msg::String::SharedPtr msg) {
  RCLCPP_INFO(this->get_logger(), "收到切换指令: %s", msg->data.c_str());
  
  if (msg->data == "True" || msg->data == "true" || msg->data == "1") {
    if (switching_) {
      RCLCPP_WARN(this->get_logger(), "切换正在进行中，忽略本次指令");
      return;
    }
    performSwitch();
  } else {
    RCLCPP_WARN(this->get_logger(), "忽略非触发指令: %s", msg->data.c_str());
  }
}

void MapSwitchNode::publishInitialPose(const FloorConfig &config) {
  auto pose_msg = geometry_msgs::msg::PoseWithCovarianceStamped();
  pose_msg.header.stamp = this->now();
  pose_msg.header.frame_id = map_frame_id_;
  
  pose_msg.pose.pose.position.x = config.init_x;
  pose_msg.pose.pose.position.y = config.init_y;
  pose_msg.pose.pose.position.z = 0.0;
  
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, config.init_yaw);
  pose_msg.pose.pose.orientation = tf2::toMsg(q);
  
  // 设置协方差
  pose_msg.pose.covariance[0] = 0.25;   // x
  pose_msg.pose.covariance[7] = 0.25;   // y
  pose_msg.pose.covariance[35] = 0.07;  // yaw
  
  initial_pose_pub_->publish(pose_msg);
  RCLCPP_INFO(this->get_logger(), "发布初始位姿: x=%.2f, y=%.2f, yaw=%.2f", 
              config.init_x, config.init_y, config.init_yaw);
}

void MapSwitchNode::performSwitch() {
  switching_ = true;
  // 确定目标楼层配置
  FloorConfig *target_config = nullptr;
  std::string new_floor;
  
  if (current_floor_ == "A") {
    target_config = &floor_b_;
    new_floor = "B";
  } else {
    target_config = &floor_a_;
    new_floor = "A";
  }
  
  RCLCPP_WARN(this->get_logger(), "开始切换: %s -> %s", current_floor_.c_str(), new_floor.c_str());

  // 1. 发布 PCD 路径供外部节点使用
  auto pcd_msg = std_msgs::msg::String();
  pcd_msg.data = target_config->pcd_path;
  pcd_path_pub_->publish(pcd_msg);
  RCLCPP_INFO(this->get_logger(), "发布PCD路径: %s", target_config->pcd_path.c_str());

  // 2. 切换 2D 地图 (Nav2) - 使用异步回调模式避免 executor 冲突
  if (!nav2_map_client_->wait_for_service(std::chrono::seconds(5))) {
    RCLCPP_ERROR(this->get_logger(), "Nav2服务 /map_server/load_map 不可用");
    switching_ = false;
    return;
  }

  auto nav2_req = std::make_shared<nav2_msgs::srv::LoadMap::Request>();
  nav2_req->map_url = target_config->yaml_path;
  
  // 捕获目标配置和新楼层用于回调
  auto target_config_copy = *target_config;
  auto new_floor_copy = new_floor;
  
  nav2_map_client_->async_send_request(nav2_req,
    [this, target_config_copy, new_floor_copy](rclcpp::Client<nav2_msgs::srv::LoadMap>::SharedFuture future) {
      try {
        auto response = future.get();
        RCLCPP_INFO(this->get_logger(), "2D地图切换完成, result=%d", response->result);

        // 清理全局/局部代价地图，避免旧地图膨胀残留
        if (clear_global_costmap_client_->wait_for_service(std::chrono::seconds(2))) {
          auto req = std::make_shared<nav2_msgs::srv::ClearEntireCostmap::Request>();
          clear_global_costmap_client_->async_send_request(req);
          RCLCPP_INFO(this->get_logger(), "已请求清理 global_costmap");
        } else {
          RCLCPP_WARN(this->get_logger(), "global_costmap 清理服务不可用");
        }

        if (clear_local_costmap_client_->wait_for_service(std::chrono::seconds(2))) {
          auto req = std::make_shared<nav2_msgs::srv::ClearEntireCostmap::Request>();
          clear_local_costmap_client_->async_send_request(req);
          RCLCPP_INFO(this->get_logger(), "已请求清理 local_costmap");
        } else {
          RCLCPP_WARN(this->get_logger(), "local_costmap 清理服务不可用");
        }

        // 发布初始位姿（稍等地图刷新）
        switch_timer_ = this->create_wall_timer(
          std::chrono::milliseconds(500),
          [this, target_config_copy, new_floor_copy]() {
            publishInitialPose(target_config_copy);
            current_floor_ = new_floor_copy;
            switching_ = false;
            RCLCPP_WARN(this->get_logger(), "切换完成！当前楼层: %s", current_floor_.c_str());
            if (switch_timer_) {
              switch_timer_->cancel();
            }
          });
        
      } catch (const std::exception &e) {
        RCLCPP_ERROR(this->get_logger(), "2D地图切换失败: %s", e.what());
        switching_ = false;
      }
    });
    
  RCLCPP_INFO(this->get_logger(), "已发送地图加载请求，等待响应...");
}

} // namespace map_switch

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(map_switch::MapSwitchNode)
