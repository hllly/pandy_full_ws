# Author: hll <1757853547@qq.com>
cmake_minimum_required(VERSION 3.16)
project(pandyarm_planner_stats_publishers)
find_package(ament_cmake REQUIRED)
install(DIRECTORY scripts DESTINATION lib/${PROJECT_NAME})
ament_package()
