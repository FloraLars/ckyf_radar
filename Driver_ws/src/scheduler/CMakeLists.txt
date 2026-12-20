cmake_minimum_required(VERSION 3.8)
project(scheduler)
set(CMAKE_BUILD_TYPE "RELEASE")

find_package(ament_cmake_auto REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core)
ament_auto_find_build_dependencies()

include_directories(include)

ament_auto_add_library(scheduler SHARED
  src/scheduler.cpp
)
target_include_directories(scheduler PUBLIC ${OpenCV_INCLUDE_DIRS})
target_link_libraries(scheduler pthread ${OpenCV_LIBS})

ament_auto_package()
