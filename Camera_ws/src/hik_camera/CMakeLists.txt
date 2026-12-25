cmake_minimum_required(VERSION 3.8)
project(hik_camera)
# Keep runtime assertions enabled in Release builds.
add_compile_options(-UNDEBUG)
set(CMAKE_BUILD_TYPE "RELEASE")
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake_auto REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)
find_package(yaml-cpp REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)
ament_auto_find_build_dependencies()
find_package(detector REQUIRED)
find_package(armor_detector REQUIRED)
find_package(botsort REQUIRED)
find_package(projection REQUIRED)
find_package(lidar_fusion REQUIRED)
find_package(camera_calibration REQUIRED)

set(MVS_ROOT "/opt/MVS")
set(MVS_INCLUDE "${MVS_ROOT}/include")
set(MVS_LIB_DIR "${MVS_ROOT}/lib/64")

add_library(MvCameraControl SHARED IMPORTED)
set_target_properties(MvCameraControl PROPERTIES
  IMPORTED_LOCATION "${MVS_LIB_DIR}/libMvCameraControl.so"
  INTERFACE_INCLUDE_DIRECTORIES "${MVS_INCLUDE}"
)

include_directories(include)

ament_auto_add_library(hik_camera SHARED
  src/sdk_guard.cpp
  src/camera_config.cpp
  src/hik_camera.cpp
  src/main_camera.cpp
  src/aux_camera.cpp
)
target_include_directories(hik_camera PUBLIC
  ${OpenCV_INCLUDE_DIRS}
  ${MVS_INCLUDE}
)
target_link_libraries(hik_camera
  MvCameraControl
  ${OpenCV_LIBS}
  yaml-cpp
  pthread
)
set_target_properties(hik_camera PROPERTIES
  BUILD_RPATH "${MVS_LIB_DIR}"
  INSTALL_RPATH "${MVS_LIB_DIR}"
)

ament_auto_add_executable(hik_camera_node src/main.cpp)
target_link_libraries(hik_camera_node hik_camera Qt5::Widgets lidar_fusion::lidar_fusion projection::projection camera_calibration::camera_calibration)
set_target_properties(hik_camera_node PROPERTIES
  BUILD_RPATH "${MVS_LIB_DIR}"
  INSTALL_RPATH "${MVS_LIB_DIR}"
)


if(BUILD_TESTING)
  add_executable(test_timing test/test_timing.cpp)
  add_test(NAME timing COMMAND test_timing)
  add_test(NAME launch_roles COMMAND /usr/bin/python3 -B "${CMAKE_CURRENT_SOURCE_DIR}/test/test_launch.py")
  add_executable(config_test test/config_test.cpp src/camera_config.cpp)
  target_link_libraries(config_test Qt5::Core yaml-cpp)
  add_test(NAME config_isolation COMMAND config_test "${CMAKE_CURRENT_SOURCE_DIR}/config")
  ament_auto_add_executable(check_projection test/check_projection.cpp)
  target_link_libraries(check_projection hik_camera projection::projection)
  ament_auto_add_executable(test_models test/test_models.cpp)
  target_link_libraries(test_models ${OpenCV_LIBS})
endif()

install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../../../models/" DESTINATION share/hik_camera/models FILES_MATCHING PATTERN "*.engine")
ament_auto_package(INSTALL_TO_SHARE config launch)
