cmake_minimum_required(VERSION 3.8)
project(trajectory_generator)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 查找依赖
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(px4_msgs REQUIRED)  # 🔥 替代mavros_msgs
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Curses QUIET)

# acados
set(ACADOS_INSTALL_DIR "$ENV{HOME}/acados")
include_directories(
  include
  ${ACADOS_INSTALL_DIR}/include
  ${ACADOS_INSTALL_DIR}/include/blasfeo/include
  ${ACADOS_INSTALL_DIR}/include/hpipm/include
  ${CMAKE_CURRENT_SOURCE_DIR}/c_generated_code
  ${EIGEN3_INCLUDE_DIR}
)

link_directories(${ACADOS_INSTALL_DIR}/lib)

# 收集acados生成的C文件
file(GLOB_RECURSE ACADOS_GEN_SRCS
  "${CMAKE_CURRENT_SOURCE_DIR}/c_generated_code/*.c"
)
list(FILTER ACADOS_GEN_SRCS EXCLUDE REGEX ".*main.*\\.c$")

add_library(xingying_receiver
  src/xingying_receiver.cpp
  src/coordinate_transform.cpp
)

add_library(nmpc_node_core
  src/nmpc_node.cpp
  src/communication_module.cpp
  src/model_predictive_control.cpp
  ${ACADOS_GEN_SRCS}
)

add_executable(nmpc_real_node
  src/main_real.cpp
  src/planner.cpp
  src/trajectory_generator.cpp
)

add_executable(nmpc_gazebo_node
  src/main_gazebo.cpp
  src/planner.cpp
  src/trajectory_generator.cpp
)

ament_target_dependencies(xingying_receiver
  rclcpp
  geometry_msgs
  Eigen3
)

ament_target_dependencies(nmpc_node_core
  rclcpp
  geometry_msgs
  nav_msgs
  mavros_msgs
  Eigen3
)

target_link_libraries(nmpc_node_core
  xingying_receiver
  acados
  blasfeo
  hpipm
  m
)

ament_target_dependencies(nmpc_real_node
  rclcpp
  mavros_msgs
  Eigen3
)

ament_target_dependencies(nmpc_gazebo_node
  rclcpp
  geometry_msgs
  nav_msgs
  mavros_msgs
  Eigen3
)

target_link_libraries(nmpc_real_node
  nmpc_node_core
)

target_link_libraries(nmpc_gazebo_node
  nmpc_node_core
)

if(Curses_FOUND)
  add_executable(flight_tui_node
    src/flight_tui_node.cpp
  )

  target_include_directories(flight_tui_node PRIVATE
    ${CURSES_INCLUDE_DIRS}
  )

  ament_target_dependencies(flight_tui_node
    rclcpp
    geometry_msgs
    nav_msgs
    mavros_msgs
    px4_msgs
  )

  target_link_libraries(flight_tui_node
    ${CURSES_LIBRARIES}
  )
else()
  message(WARNING "Curses not found, skipping flight_tui_node build")
endif()

install(TARGETS xingying_receiver
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS nmpc_node_core
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS nmpc_real_node nmpc_gazebo_node
  DESTINATION lib/${PROJECT_NAME}
)

if(TARGET flight_tui_node)
  install(TARGETS flight_tui_node
    DESTINATION lib/${PROJECT_NAME}
  )
endif()

install(DIRECTORY
  include/
  DESTINATION include
)

install(DIRECTORY
  launch config worlds #rviz
  DESTINATION share/${PROJECT_NAME}/
)

install(PROGRAMS
  scripts/plot_3d_trajectory.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_dependencies(
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  mavros_msgs
  px4_msgs
  tf2
  tf2_geometry_msgs
  Eigen3
)

ament_package()
