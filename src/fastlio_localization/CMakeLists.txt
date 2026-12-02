cmake_minimum_required(VERSION 3.14)
project(fastlio_localization)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_definitions(-DROOT_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/\")

find_package(ament_cmake REQUIRED)
find_package(interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(tf2_ros REQUIRED)

message("Current CPU archtecture: ${CMAKE_SYSTEM_PROCESSOR}")
if(CMAKE_SYSTEM_PROCESSOR MATCHES "(x86)|(X86)|(amd64)|(AMD64)|(aarch32)|(AARCH32)|(aarch64)|(AARCH64)")
  include(ProcessorCount)
  ProcessorCount(N)
  message("Processer number:  ${N}")
  if(N GREATER 8)
    add_definitions(-DMP_EN)
    add_definitions(-DMP_PROC_NUM=4)
    add_definitions(-DBNB_PROC_NUM=6)
    message("core for MP: 4")
  elseif(N GREATER 6)
    add_definitions(-DMP_EN)
    add_definitions(-DMP_PROC_NUM=3)
    add_definitions(-DBNB_PROC_NUM=4)
    message("core for MP: 3")
  else()
    add_definitions(-DMP_EN)
    add_definitions(-DMP_PROC_NUM=2)
    add_definitions(-DBNB_PROC_NUM=2)
    message("core for MP: 2")
  endif()
else()
  add_definitions(-DMP_PROC_NUM=1)
  add_definitions(-DBNB_PROC_NUM=1)
endif()

find_package(OpenMP QUIET)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS}   ${OpenMP_C_FLAGS}")

if(NOT DEFINED BUILD_CUDA)
  find_package(CUDA QUIET)
endif()
option(BUILD_CUDA "Build the CUDA BBS3D backend" ${CUDA_FOUND})
if (BUILD_CUDA)
  add_definitions(-DUSE_CUDA)
  find_package(CUDA REQUIRED)
  include_directories(${CUDA_INCLUDE_DIRS})
  link_directories(${CUDA_LIBRARY_DIRS})
  set(CUDA_NVCC_FLAGS ${CUDA_NVCC_FLAGS} -std=c++17)
endif()

find_package(Eigen3 REQUIRED)
find_package(PCL 1.8 REQUIRED)

include_directories(
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS})

add_library(cpu_bbs3d
  include/global_localization/bbs3d/cpu_bbs3d/bbs3d.cpp
  include/global_localization/bbs3d/cpu_bbs3d/voxelmaps.cpp
  include/global_localization/bbs3d/cpu_bbs3d/voxelmaps_io.cpp
)

if(BUILD_CUDA)
  cuda_add_library(gpu_bbs3d
    include/global_localization/bbs3d/gpu_bbs3d/bbs3d.cu
    include/global_localization/bbs3d/gpu_bbs3d/calc_score.cu
    include/global_localization/bbs3d/gpu_bbs3d/voxelmaps.cu
    include/global_localization/bbs3d/gpu_bbs3d/stream_manager/check_error.cu
    include/global_localization/bbs3d/gpu_bbs3d/voxelmaps_io.cu
  )
endif()

include_directories(include)
add_executable(fastlio_localization_ros2 src/ros2_main.cpp
  include/ikd-Tree/ikd_Tree.cpp
  include/global_localization/scancontext/Scancontext.cpp
  include/system/frontend/ImuProcessor.cpp
  include/system/frontend/use-ikfom.cpp
  include/system/System.hpp)
target_link_libraries(fastlio_localization_ros2 stdc++fs ${PCL_LIBRARIES})
if(BUILD_CUDA)
  target_link_libraries(fastlio_localization_ros2 gpu_bbs3d)
else()
  target_link_libraries(fastlio_localization_ros2 cpu_bbs3d)
endif()
ament_target_dependencies(fastlio_localization_ros2 rclcpp sensor_msgs nav_msgs tf2_ros interfaces pcl_conversions geometry_msgs)

add_executable(voxelmaps_saver src/voxelmaps_saver_ros2.cpp)
target_link_libraries(voxelmaps_saver cpu_bbs3d ${PCL_LIBRARIES})
ament_target_dependencies(voxelmaps_saver rclcpp)

install(TARGETS fastlio_localization_ros2 voxelmaps_saver DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config rviz_cfg DESTINATION share/${PROJECT_NAME})
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})

ament_package()
