cmake_minimum_required(VERSION 3.8)
project(spc_bringup)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)

ament_python_install_package(${PROJECT_NAME})
add_executable(shadow_monitor src/shadow_monitor.cpp)
target_compile_features(shadow_monitor PRIVATE cxx_std_17)
target_include_directories(shadow_monitor PRIVATE include)
ament_target_dependencies(shadow_monitor rclcpp sensor_msgs tf2_msgs)

install(TARGETS shadow_monitor DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME} PATTERN "__pycache__" EXCLUDE)
install(FILES ../../config/spc_params.yaml DESTINATION share/${PROJECT_NAME}/config)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_shadow_ros test/test_shadow_ros.py
    ENV "SHADOW_MONITOR=$<TARGET_FILE:shadow_monitor>" "ROS_LOCALHOST_ONLY=1"
    TIMEOUT 40)
  ament_add_gtest(test_monitor test/test_monitor.cpp)
  target_compile_features(test_monitor PRIVATE cxx_std_17)
  target_include_directories(test_monitor PRIVATE include)
endif()

ament_package()
