cmake_minimum_required(VERSION 3.10)
project(RayTracer CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(Threads REQUIRED)
add_executable(raytracer
  src/main.cpp src/scene.cpp src/bvh.cpp src/renderer.cpp src/stb_impl.cpp
  external/tinyxml2.cpp)
target_include_directories(raytracer PRIVATE external)
target_link_libraries(raytracer PRIVATE Threads::Threads)
