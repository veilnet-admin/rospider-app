cmake_minimum_required(VERSION 3.18.1)
project(vslam_native LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(vslam_native SHARED
  cbor_ros.cpp
  frontend.cpp
  lidar.cpp
  map_backend.cpp
  vslam_engine.cpp
  vslam_jni.cpp
)

# Preserve IEEE-754 finite/NaN checks (do not use -ffast-math in a shared library)
target_compile_options(vslam_native PRIVATE -O3 -fno-math-errno -fno-trapping-math -Wall -Wextra)

find_library(log-lib log)
target_link_libraries(vslam_native ${log-lib})
