cmake_minimum_required(VERSION 3.8)
project(diff_drive_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(PkgConfig REQUIRED)

# Use pkg-config to find the libserial library, which creates an imported target
pkg_check_modules(Serial REQUIRED IMPORTED_TARGET libserial)

# Add the main executable
add_executable(diff_drive_node src/diff_drive_node.cpp)

# --- 新增 ---
# 添加红外传感器节点的可执行文件
add_executable(ir_sensor_node src/ir_sensor_node.cpp)
# --- 结束新增 ---

ament_target_dependencies(
  diff_drive_node
  "rclcpp"
  "geometry_msgs"
  "nav_msgs"
  "sensor_msgs"
  "tf2_ros"
)

# --- 新增 ---
# 为红外传感器节点添加依赖
ament_target_dependencies(
  ir_sensor_node
  "rclcpp"
  "sensor_msgs"
)
# --- 结束新增 ---

# Link the Serial library using the imported target from pkg-config
target_link_libraries(diff_drive_node PkgConfig::Serial)

# --- 新增 ---
# 为红外传感器节点链接libserial库
target_link_libraries(ir_sensor_node PkgConfig::Serial)
# --- 结束新增 ---


# Install the executable
install(
  TARGETS diff_drive_node ir_sensor_node # <-- 在这里添加 ir_sensor_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files
install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# Install parameter files
install(
    DIRECTORY config
    DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()