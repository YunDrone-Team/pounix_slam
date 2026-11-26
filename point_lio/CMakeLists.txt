cmake_minimum_required(VERSION 3.16)
project(point_lio)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(livox_ros_driver2 REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters io)
find_package(OpenMP REQUIRED)
find_package(Threads REQUIRED)

add_executable(pointlio_mapping
  src/laserMapping.cpp src/li_initialization.cpp src/parameters.cpp
  src/preprocess.cpp src/Estimator.cpp src/IMU_Processing.cpp)
target_include_directories(pointlio_mapping PRIVATE include ${PCL_INCLUDE_DIRS})
target_compile_definitions(pointlio_mapping PRIVATE ROOT_DIR="./" MP_PROC_NUM=1)
target_link_libraries(pointlio_mapping Eigen3::Eigen OpenMP::OpenMP_CXX Threads::Threads ${PCL_LIBRARIES})
ament_target_dependencies(pointlio_mapping rclcpp builtin_interfaces geometry_msgs nav_msgs sensor_msgs
  std_msgs visualization_msgs tf2_ros livox_ros_driver2 pcl_conversions)

add_executable(sunray_alignment src/sunray_alignment_node.cpp src/gravity_aligner.cpp)
target_include_directories(sunray_alignment PRIVATE include)
target_link_libraries(sunray_alignment Eigen3::Eigen)
ament_target_dependencies(sunray_alignment rclcpp builtin_interfaces geometry_msgs sensor_msgs livox_ros_driver2)

add_executable(ekf_odometry_node
  src/ekf_odometry_node.cpp src/ekf_filter.cpp src/imu_process.cpp src/localization_trace.cpp)
target_include_directories(ekf_odometry_node PRIVATE include)
target_link_libraries(ekf_odometry_node Eigen3::Eigen Threads::Threads)
ament_target_dependencies(ekf_odometry_node rclcpp builtin_interfaces nav_msgs sensor_msgs geometry_msgs std_msgs tf2_ros)

install(TARGETS pointlio_mapping sunray_alignment ekf_odometry_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS ../scripts/odometry_backend.py DESTINATION lib/${PROJECT_NAME})
install(FILES LICENSE LICENSE.sunray LICENSE.ekf SUNRAY-README.md DESTINATION share/${PROJECT_NAME}/licenses)
install(FILES include/IKFoM/LICENSE DESTINATION share/${PROJECT_NAME}/licenses/IKFoM)
ament_package()
