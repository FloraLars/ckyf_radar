cmake_minimum_required(VERSION 3.8)
project(botsort LANGUAGES CXX)
# Keep runtime assertions enabled in Release builds.
add_compile_options(-UNDEBUG)
find_package(ament_cmake_auto REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core)
ament_auto_find_build_dependencies(REQUIRED pipeline_types)

ament_auto_add_library(botsort SHARED src/botsort.cpp)
target_compile_features(botsort PUBLIC cxx_std_17)
target_include_directories(botsort PUBLIC ${OpenCV_INCLUDE_DIRS})
target_link_libraries(botsort ${OpenCV_LIBS})

if(BUILD_TESTING)
  add_executable(test_botsort test/test_botsort.cpp)
  target_link_libraries(test_botsort botsort)
  add_test(NAME botsort_tracking COMMAND test_botsort)
endif()

ament_auto_package()
