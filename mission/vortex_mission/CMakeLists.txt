cmake_minimum_required(VERSION 3.8)
project(vortex_mission)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(vortex_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(spdlog REQUIRED)
find_package(fmt REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(Boost REQUIRED COMPONENTS context)

# Everything the mission needs. No ROS in here.
add_library(${PROJECT_NAME} STATIC
  src/config.cpp
  src/director.cpp
  src/mission.cpp
  src/path_reference.cpp
  src/pilot.cpp
  src/route.cpp
  src/tasks.cpp
  src/tree.cpp
  src/world.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC include)
target_link_libraries(${PROJECT_NAME} PUBLIC
  Eigen3::Eigen yaml-cpp spdlog::spdlog fmt::fmt
  behaviortree_cpp::behaviortree_cpp Boost::context)

add_executable(mission src/ros/mission_node.cpp src/ros/ros_robot.cpp)
target_link_libraries(mission ${PROJECT_NAME})
ament_target_dependencies(mission
  rclcpp rclcpp_action geometry_msgs nav_msgs std_srvs visualization_msgs
  vortex_msgs)

add_library(mock_course STATIC mock/elements.cpp mock/run.cpp mock/sim.cpp)
target_include_directories(mock_course PUBLIC mock)
target_link_libraries(mock_course PUBLIC ${PROJECT_NAME})
ament_target_dependencies(mock_course PUBLIC ament_index_cpp)

add_executable(mock mock/main.cpp)
target_link_libraries(mock mock_course)

install(TARGETS mission mock DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch trees DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_${PROJECT_NAME}
    test/test_director.cpp test/test_mission.cpp test/test_path_reference.cpp
    test/test_world.cpp)
  target_link_libraries(test_${PROJECT_NAME} mock_course)
  target_compile_definitions(test_${PROJECT_NAME} PRIVATE
    PACKAGE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
endif()

ament_package()
