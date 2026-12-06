cmake_minimum_required(VERSION 3.8)
project(lrs_follow)

# Zadanie 2: riadenie find-and-follow. Vychadza z balika lrs_control zo Zadania 1
# (Vehicle, MavrosVehicle, geometria), ale ma vlastne meno, aby sa nebil
# s lrs_control zo Zadania 1, ked su oba workspace na jednom pocitaci.

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# ---- jadro bez ROS: stavovy automat find-and-follow --------------------------
add_library(lrs_follow_core STATIC
  src/follow_executor.cpp
)
target_include_directories(lrs_follow_core PUBLIC include)

# ---- follow_mission (ROS uzol, jeden na dron) --------------------------------
add_executable(follow_mission src/follow_mission_node.cpp src/mavros_vehicle.cpp)
target_link_libraries(follow_mission lrs_follow_core)
ament_target_dependencies(follow_mission rclcpp mavros_msgs geometry_msgs sensor_msgs
  std_msgs std_srvs nav_msgs)

# ---- falosny rover na ladenie bez detektora ------------------------------------
add_executable(fake_target src/fake_target_node.cpp)
target_link_libraries(fake_target lrs_follow_core)
ament_target_dependencies(fake_target rclcpp geometry_msgs)

# ---- offline test automatu (bez ROS, bez simulatora) ---------------------------
add_executable(follow_sim test/follow_sim.cpp)
target_include_directories(follow_sim PRIVATE test)   # sim_vehicle.hpp
target_link_libraries(follow_sim lrs_follow_core)

install(TARGETS follow_mission fake_target follow_sim
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_package()
