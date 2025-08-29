cmake_minimum_required(VERSION 3.0.2)
project(vehicle_localization_util)

# Find catkin and required ROS packages
find_package(catkin REQUIRED COMPONENTS
  roscpp
  geometry_msgs
  std_msgs
  visualization_msgs
  tf2
  tf2_eigen
  tf2_geometry_msgs
  message_generation
  sensor_msgs
  ndt_omp
  tf2_ros
)
find_package(PCL REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED COMPONENTS system)

# Add message files
add_message_files(
  DIRECTORY msg
  FILES
    TypeDataUpdatePoint.msg
)

# Add service files
add_service_files(
  DIRECTORY srv
  FILES
    updatePoints.srv
    SetLocalMap.srv
    PoseWithCovarianceStamped.srv
)

# Generate messages and services
generate_messages(
  DEPENDENCIES
    sensor_msgs
    std_msgs
)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${PROJECT_NAME}
  CATKIN_DEPENDS
    roscpp
    geometry_msgs
    std_msgs
    visualization_msgs
    tf2
    tf2_eigen
    tf2_geometry_msgs
  DEPENDS
    EIGEN3
    Boost
    PCL
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
  ${Boost_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)

add_library(${PROJECT_NAME}
  src/vehicle_localization_util/util_func.cpp
  src/vehicle_localization_util/covariance_ellipse.cpp
  src/vehicle_localization_util/smart_pose_buffer.cpp
  src/vehicle_localization_util/tree_structured_parzen_estimator.cpp
  
  src/basic_process_operations/monte_carlo.cpp
  src/basic_process_operations/func_base.cpp
)

add_dependencies(${PROJECT_NAME} ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

# Link libraries
target_link_libraries(${PROJECT_NAME}
  ${catkin_LIBRARIES}
  ${EIGEN3_LIBRARIES}
  ${Boost_LIBRARIES}
  ${PCL_INCLUDE_DIRS}
)

# Install headers
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.h" PATTERN "*.hpp"
  PATTERN ".svn" EXCLUDE
)

# Install the library
install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)