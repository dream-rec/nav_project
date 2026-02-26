cmake_minimum_required(VERSION 3.8)
project(map_switch)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

# 生成 C++ 库
ament_auto_add_library(${PROJECT_NAME}_lib SHARED
  DIRECTORY src
)

# 注册组件节点
rclcpp_components_register_node(${PROJECT_NAME}_lib
  PLUGIN map_switch::MapSwitchNode
  EXECUTABLE map_switch_node
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_auto_package(
  INSTALL_TO_SHARE
  launch
  config
)
