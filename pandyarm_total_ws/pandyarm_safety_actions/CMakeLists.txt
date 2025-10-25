# Author: hll <1757853547@qq.com>
cmake_minimum_required(VERSION 3.16)
project(pandyarm_safety_actions)
find_package(ament_cmake REQUIRED)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/safety_controller_bridge.py scripts/canopen_sdo_safety.py scripts/retreat_executor.py DESTINATION lib/${PROJECT_NAME})
ament_package()
