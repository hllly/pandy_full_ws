# Author: hll <1757853547@qq.com>
cmake_minimum_required(VERSION 3.16)
project(pandyarm_moveit_world_audit)
find_package(ament_cmake REQUIRED)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/world_audit.py DESTINATION lib/${PROJECT_NAME})
ament_package()
