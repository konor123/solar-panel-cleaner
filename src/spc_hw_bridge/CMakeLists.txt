cmake_minimum_required(VERSION 3.18)
project(spc_hw_bridge)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rmw REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Threads REQUIRED)
find_library(TURBOJPEG_LIBRARY turbojpeg REQUIRED)

ament_python_install_package(${PROJECT_NAME})
add_library(capture_devices STATIC src/camera.cpp src/imu.cpp src/imu_port.cpp src/linux_devices.cpp)
target_compile_features(capture_devices PUBLIC cxx_std_17)
target_include_directories(capture_devices PUBLIC include)
ament_target_dependencies(capture_devices sensor_msgs)
target_link_libraries(capture_devices ${TURBOJPEG_LIBRARY})

add_executable(sensor_capture src/sensor_capture.cpp)
target_link_libraries(sensor_capture capture_devices Threads::Threads)
ament_target_dependencies(sensor_capture rclcpp rmw sensor_msgs)
install(TARGETS sensor_capture DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  add_executable(sensor_capture_fixture src/sensor_capture.cpp test/capture_fixture.cpp)
  target_link_libraries(sensor_capture_fixture capture_devices Threads::Threads)
  ament_target_dependencies(sensor_capture_fixture rclcpp rmw sensor_msgs)
  target_include_directories(sensor_capture_fixture PRIVATE src)
  foreach(stop competing_writer imu_silent sigint)
    ament_add_pytest_test(test_capture_${stop} test/test_capture_ros.py
      ENV "CAPTURE_FIXTURE=$<TARGET_FILE:sensor_capture_fixture>" "CAPTURE_STOP=${stop}"
          "ROS_LOCALHOST_ONLY=1"
      TIMEOUT 40)
  endforeach()
  ament_add_gtest(test_imu test/test_imu.cpp)
  target_link_libraries(test_imu capture_devices)
endif()

ament_package()
