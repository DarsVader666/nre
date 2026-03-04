cmake_minimum_required(VERSION 3.0.2)
project(trajectory_generator)

# 设置 C++ 标准（推荐方式）
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  geometry_msgs
  mavros_msgs
  nav_msgs
  sensor_msgs
  std_msgs
)

find_package(Eigen3 REQUIRED)

# ========== acados 配置 ==========
set(ACADOS_INSTALL_DIR "$ENV{HOME}/acados")  # 根据您的实际路径

# 包含 acados 头文件
include_directories(
  ${ACADOS_INSTALL_DIR}/include
  ${ACADOS_INSTALL_DIR}/include/blasfeo/include
  ${ACADOS_INSTALL_DIR}/include/hpipm/include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
)

# 添加 acados 库搜索路径
link_directories(${ACADOS_INSTALL_DIR}/lib)

# 生成的 C 代码路径
set(ACADOS_GENERATED_DIR "${CMAKE_CURRENT_SOURCE_DIR}/c_generated_code")
include_directories(${ACADOS_GENERATED_DIR})

# 收集所有 acados 生成的源文件（递归所有子目录）
file(GLOB_RECURSE ACADOS_GEN_SRCS
    "${ACADOS_GENERATED_DIR}/*.c"
)
# 排除 main 文件（如果有）
list(REMOVE_ITEM ACADOS_GEN_SRCS
    "${ACADOS_GENERATED_DIR}/main_quadrotor_nmpc.c"
    "${ACADOS_GENERATED_DIR}/main_sim_quadrotor_nmpc.c"
)

# 如果递归仍然没找到 quadrotor_model 下的文件，可以显式添加（可选）
# file(GLOB ACADOS_MODEL_SRCS "${ACADOS_GENERATED_DIR}/quadrotor_model/*.c")
# list(APPEND ACADOS_GEN_SRCS ${ACADOS_MODEL_SRCS})

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${PROJECT_NAME}
  CATKIN_DEPENDS roscpp geometry_msgs mavros_msgs
  DEPENDS EIGEN3
)

include_directories(
  include
)

# ========== 构建可执行文件 ==========
add_executable(offb_node
  src/control.cpp
  src/planner.cpp
  src/trajectory_generator.cpp
  src/model_predictive_control.cpp
  ${ACADOS_GEN_SRCS}   # 注意变量名一致！
)

# 查找 acados 库（避免路径冲突）
find_library(ACADOS_LIB acados PATHS ${ACADOS_INSTALL_DIR}/lib NO_DEFAULT_PATH)
find_library(BLASFEO_LIB blasfeo PATHS ${ACADOS_INSTALL_DIR}/lib NO_DEFAULT_PATH)
find_library(HPIPM_LIB hpipm PATHS ${ACADOS_INSTALL_DIR}/lib NO_DEFAULT_PATH)

target_link_libraries(offb_node
  ${catkin_LIBRARIES}
  ${ACADOS_LIB}
  ${BLASFEO_LIB}
  ${HPIPM_LIB}
  m  # 数学库
)

# 添加依赖（可选）
add_dependencies(offb_node
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)