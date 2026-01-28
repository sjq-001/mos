cmake_minimum_required(VERSION 3.8)
project(trajectory_controllers)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 查找依赖
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(control_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

# 包含头文件目录
include_directories(
  include
  ${EIGEN3_INCLUDE_DIRS}
)

# 编译自适应模糊PID
add_executable(adaptive_fuzzy_pid src/adaptive_fuzzy_pid.cpp)
ament_target_dependencies(adaptive_fuzzy_pid
  rclcpp
  sensor_msgs
  trajectory_msgs
  control_msgs
)
install(TARGETS adaptive_fuzzy_pid
  DESTINATION lib/${PROJECT_NAME}
)

# 编译MPC求解器和控制器
add_executable(mpc_controller 
  src/mpc_controller.cpp
  src/mpc_solver.cpp
)
ament_target_dependencies(mpc_controller
  rclcpp
  sensor_msgs
  trajectory_msgs
)
target_include_directories(mpc_controller PUBLIC
  ${EIGEN3_INCLUDE_DIRS}
  include
)
install(TARGETS mpc_controller
  DESTINATION lib/${PROJECT_NAME}
)

# 编译TransformerMPC
add_executable(transformer_mpc src/transformer_mpc.cpp src/mpc_solver.cpp)
ament_target_dependencies(transformer_mpc
  rclcpp
  sensor_msgs
  trajectory_msgs
)
target_include_directories(transformer_mpc PUBLIC
  ${EIGEN3_INCLUDE_DIRS}
  include
)
install(TARGETS transformer_mpc
  DESTINATION lib/${PROJECT_NAME}
)

# 编译轨迹生成器
add_executable(trajectory_generator src/trajectory_generator.cpp)
ament_target_dependencies(trajectory_generator
  rclcpp
  trajectory_msgs
  geometry_msgs
)
install(TARGETS trajectory_generator
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

# 添加GhostMPC控制器
add_executable(ghost_mpc_controller
  src/ghost_mpc_controller.cpp
  src/ghost_mpc_solver.cpp
  src/ghost_attention.cpp
)
ament_target_dependencies(ghost_mpc_controller
  rclcpp
  sensor_msgs
  trajectory_msgs
  std_msgs
)
target_include_directories(ghost_mpc_controller PUBLIC
  ${EIGEN3_INCLUDE_DIRS}
  include
)
install(TARGETS ghost_mpc_controller
  DESTINATION lib/${PROJECT_NAME}
)

# 添加性能分析工具
add_executable(ghost_mpc_analyzer
  src/performance_analyzer.cpp
)
ament_target_dependencies(ghost_mpc_analyzer
  rclcpp
  std_msgs
)
install(TARGETS ghost_mpc_analyzer
  DESTINATION lib/${PROJECT_NAME}
)
