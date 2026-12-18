cmake_minimum_required(VERSION 3.8)
project(spc_vision)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/camera_grid scripts/dock_face DESTINATION lib/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_camera_grid_ros test/test_camera_grid_ros.py
    ENV "CAMERA_GRID_EXE=${CMAKE_INSTALL_PREFIX}/lib/${PROJECT_NAME}/camera_grid"
        "ROS_LOCALHOST_ONLY=1"
    TIMEOUT 90)
  ament_add_pytest_test(test_dock_face_ros test/test_dock_face_ros.py
    ENV "DOCK_FACE_EXE=${CMAKE_INSTALL_PREFIX}/lib/${PROJECT_NAME}/dock_face"
        "ROS_LOCALHOST_ONLY=1"
    TIMEOUT 90)
endif()

ament_package()
