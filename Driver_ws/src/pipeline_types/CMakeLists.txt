cmake_minimum_required(VERSION 3.8)
project(pipeline_types)
set(CMAKE_BUILD_TYPE "RELEASE")

find_package(ament_cmake_auto REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core)
ament_auto_find_build_dependencies()

include_directories(include)

ament_auto_add_library(pipeline_types SHARED
  src/pipeline_types.cpp
)
target_include_directories(pipeline_types PUBLIC ${OpenCV_INCLUDE_DIRS})
target_link_libraries(pipeline_types ${OpenCV_LIBS})

ament_auto_package()
