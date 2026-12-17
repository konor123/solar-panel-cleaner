cmake_minimum_required(VERSION 3.8)
project(spc_safety)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_safety_replay test/test_safety_replay.py
    ENV "ROS_LOCALHOST_ONLY=1" "ROS_DOMAIN_ID=87" TIMEOUT 45)
endif()

ament_package()
