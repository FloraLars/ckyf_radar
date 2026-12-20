cmake_minimum_required(VERSION 3.8)
project(radar_ui)
set(CMAKE_BUILD_TYPE "RELEASE")

find_package(ament_cmake_auto REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core)
ament_auto_find_build_dependencies()

include_directories(include)

ament_auto_add_library(radar_ui SHARED
  src/radar_ui.cpp
)
target_include_directories(radar_ui PUBLIC ${OpenCV_INCLUDE_DIRS})
target_link_libraries(radar_ui ${OpenCV_LIBS})

ament_auto_package()
