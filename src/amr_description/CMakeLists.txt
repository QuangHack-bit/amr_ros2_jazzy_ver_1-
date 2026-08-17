cmake_minimum_required(VERSION 3.8)
project(amr_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)
# 2. BIÊN DỊCH NODE VIRTUAL STM32 TỪ THƯ MỤC MỚI
add_executable(virtual_stm32_node virtual_stm32/stm32.cpp)
ament_target_dependencies(virtual_stm32_node rclcpp sensor_msgs std_msgs)

add_executable(fk_node virtual_stm32/fk_node.cpp)
# <--- BỔ SUNG geometry_msgs VÀO DANH SÁCH LIÊN KẾT CỦA fk_node
ament_target_dependencies(fk_node rclcpp std_msgs nav_msgs tf2 tf2_ros geometry_msgs)

add_executable(ik_node virtual_stm32/ik_node.cpp)
ament_target_dependencies(ik_node rclcpp geometry_msgs std_msgs)

install(TARGETS
  virtual_stm32_node
  fk_node
  ik_node
  DESTINATION lib/${PROJECT_NAME}
)
install(
  DIRECTORY urdf launch rviz world config maps
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
