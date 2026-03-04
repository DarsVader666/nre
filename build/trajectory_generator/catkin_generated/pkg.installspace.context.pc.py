# generated from catkin/cmake/template/pkg.context.pc.in
CATKIN_PACKAGE_PREFIX = ""
PROJECT_PKG_CONFIG_INCLUDE_DIRS = "${prefix}/include;/usr/local/include/eigen3".split(';') if "${prefix}/include;/usr/local/include/eigen3" != "" else []
PROJECT_CATKIN_DEPENDS = "roscpp;geometry_msgs;mavros_msgs".replace(';', ' ')
PKG_CONFIG_LIBRARIES_WITH_PREFIX = "-ltrajectory_generator".split(';') if "-ltrajectory_generator" != "" else []
PROJECT_NAME = "trajectory_generator"
PROJECT_SPACE_DIR = "/home/d1c/re/install"
PROJECT_VERSION = "0.0.0"
