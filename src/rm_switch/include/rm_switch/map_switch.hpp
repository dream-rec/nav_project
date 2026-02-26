#ifndef MAP_SWITCH_MAP_SWITCH_HPP
#define MAP_SWITCH_MAP_SWITCH_HPP

#include <string>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav2_msgs/srv/load_map.hpp>
#include <nav2_msgs/srv/clear_entire_costmap.hpp>

namespace map_switch {

// 楼层配置
struct FloorConfig {
  std::string yaml_path;
  std::string pcd_path;
  double init_x;
  double init_y;
  double init_yaw;
};

class MapSwitchNode : public rclcpp::Node {
public:
  explicit MapSwitchNode(const rclcpp::NodeOptions &options);

private:
  void switchTriggerCallback(const std_msgs::msg::String::SharedPtr msg);
  void performSwitch();
  void loadFloorConfig(const std::string &floor_name, FloorConfig &config);
  void publishInitialPose(const FloorConfig &config);

  // 话题订阅/发布
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr switch_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pcd_path_pub_;
  
  // 服务客户端
  rclcpp::Client<nav2_msgs::srv::LoadMap>::SharedPtr nav2_map_client_;
  rclcpp::Client<nav2_msgs::srv::ClearEntireCostmap>::SharedPtr clear_global_costmap_client_;
  rclcpp::Client<nav2_msgs::srv::ClearEntireCostmap>::SharedPtr clear_local_costmap_client_;

  // 计时器与状态
  rclcpp::TimerBase::SharedPtr switch_timer_;
  bool switching_ = false;

  // 楼层配置
  FloorConfig floor_a_;
  FloorConfig floor_b_;
  std::string current_floor_;
  std::string target_floor_;
  
  double service_timeout_sec_;
  std::string map_frame_id_;
};

} // namespace map_switch

#endif // MAP_SWITCH_MAP_SWITCH_HPP
