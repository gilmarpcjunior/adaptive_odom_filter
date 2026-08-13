cmake_minimum_required(VERSION 3.16)
project(adaptive_odom_filter)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
include(CTest)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(rtabmap_msgs REQUIRED)
find_package(cloud_msgs QUIET)

set(ros_dependencies
  rclcpp nav_msgs sensor_msgs std_msgs std_srvs geometry_msgs
  tf2 tf2_ros tf2_geometry_msgs rtabmap_msgs)
if(cloud_msgs_FOUND)
  list(APPEND ros_dependencies cloud_msgs)
endif()

# Canonical v2 engine: no ROS headers, runtime, executor, or callback state.
add_library(adaptive_odom_filter_core STATIC src/ekf_adaptive_tools.cpp)
target_include_directories(adaptive_odom_filter_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(adaptive_odom_filter_core PUBLIC Eigen3::Eigen)

# Shared package library retained for downstream package compatibility. The
# node and all required tests link the explicit ROS-free core target above.
add_library(adaptive_odom_filter SHARED src/ekf_adaptive_tools.cpp)
target_include_directories(adaptive_odom_filter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(adaptive_odom_filter PUBLIC Eigen3::Eigen)

# Legacy 42-state experiments are isolated from the canonical v2 library.
add_library(adaptive_odom_filter_legacy SHARED
  src/adaptive_robust_ekf.cpp
  src/alphaBetaFilter.cpp)
target_include_directories(adaptive_odom_filter_legacy PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(adaptive_odom_filter_legacy Eigen3::Eigen)
ament_target_dependencies(adaptive_odom_filter_legacy ${ros_dependencies})

add_executable(EKFAdaptiveFilter src/EKFAdaptiveFilter.cpp)
target_link_libraries(EKFAdaptiveFilter adaptive_odom_filter_core)
ament_target_dependencies(EKFAdaptiveFilter ${ros_dependencies})

add_executable(adaptive_odom_filter_node src/EKFAdaptiveFilter.cpp)
target_link_libraries(adaptive_odom_filter_node adaptive_odom_filter_core)
ament_target_dependencies(adaptive_odom_filter_node ${ros_dependencies})

add_executable(EKFRobustAdaptiveFilter src/EKFRobustAdaptiveFilter.cpp)
target_link_libraries(EKFRobustAdaptiveFilter adaptive_odom_filter_legacy)
ament_target_dependencies(EKFRobustAdaptiveFilter ${ros_dependencies})

if(BUILD_TESTING)
  add_executable(adaptive_odom_filter_math_reference tests_v2_math.cpp)
  add_executable(adaptive_odom_filter_execution_smoke tests_execution_contract_smoke.cpp)
  add_executable(adaptive_odom_filter_trace_smoke tests_diagnostic_trace_smoke.cpp)
  add_executable(adaptive_odom_filter_v2_behavior tests_v2_behavior.cpp)
  add_executable(adaptive_odom_filter_v2_standalone_replay tests_v2_standalone_replay.cpp)
  add_executable(adaptive_odom_filter_v2_canonical_trace_replay tests_v2_canonical_trace_replay.cpp)
  add_executable(adaptive_odom_filter_tsan_adversarial tests_v2_tsan_adversarial.cpp)
  foreach(test_target IN ITEMS adaptive_odom_filter_math_reference adaptive_odom_filter_execution_smoke
                              adaptive_odom_filter_trace_smoke adaptive_odom_filter_v2_behavior
                              adaptive_odom_filter_v2_standalone_replay adaptive_odom_filter_v2_canonical_trace_replay adaptive_odom_filter_tsan_adversarial)
    target_link_libraries(${test_target} PRIVATE adaptive_odom_filter_core)
    target_include_directories(${test_target} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  endforeach()
  add_test(NAME adaptive_odom_filter_math_reference COMMAND adaptive_odom_filter_math_reference)
  add_test(NAME adaptive_odom_filter_execution_smoke COMMAND adaptive_odom_filter_execution_smoke)
  add_test(NAME adaptive_odom_filter_trace_smoke COMMAND adaptive_odom_filter_trace_smoke)
  add_test(NAME adaptive_odom_filter_v2_behavior COMMAND adaptive_odom_filter_v2_behavior)
  add_test(NAME adaptive_odom_filter_v2_standalone_replay COMMAND adaptive_odom_filter_v2_standalone_replay)
  add_test(NAME adaptive_odom_filter_tsan_adversarial COMMAND adaptive_odom_filter_tsan_adversarial)
endif()

install(PROGRAMS
  scripts/fake_odometry_path.py
  scripts/computational_analysis.py
  scripts/corrected_wheel_odometry.py
  scripts/replay_final_pipeline.sh
  scripts/smoke_test_final_replay.sh
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(TARGETS adaptive_odom_filter_core adaptive_odom_filter adaptive_odom_filter_legacy
                EKFAdaptiveFilter adaptive_odom_filter_node EKFRobustAdaptiveFilter
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${ros_dependencies})
ament_export_include_directories(include)
ament_package()
