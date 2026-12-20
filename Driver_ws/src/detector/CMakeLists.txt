cmake_minimum_required(VERSION 3.18)
project(detector)
set(CMAKE_BUILD_TYPE "RELEASE")

find_package(ament_cmake_auto REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)
ament_auto_find_build_dependencies()
find_package(CUDAToolkit REQUIRED)
set(CMAKE_CUDA_COMPILER "${CUDAToolkit_NVCC_EXECUTABLE}")
set(CMAKE_CUDA_ARCHITECTURES 120 CACHE STRING "CUDA target including forward-compatible PTX")
enable_language(CUDA)
set(CMAKE_CUDA_STANDARD 17)

include_directories(include)

ament_auto_add_library(detector SHARED
  src/detector.cpp
  src/preprocess.cu
)
target_include_directories(detector PUBLIC ${OpenCV_INCLUDE_DIRS})
target_link_libraries(detector CUDA::cudart ${OpenCV_LIBS})

ament_auto_add_executable(test_inference test/test_inference.cpp)
target_link_libraries(test_inference detector CUDA::cudart)

ament_auto_add_executable(test_detector test/test_detector.cpp)
target_link_libraries(test_detector detector ${OpenCV_LIBS})

if(BUILD_TESTING)
  add_executable(test_postprocess test/test_postprocess.cpp)
  ament_target_dependencies(test_postprocess pipeline_types OpenCV)
  add_test(NAME vehicle_postprocess COMMAND test_postprocess)
endif()

ament_auto_package()
