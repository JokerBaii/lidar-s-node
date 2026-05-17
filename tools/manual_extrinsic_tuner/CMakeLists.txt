cmake_minimum_required(VERSION 3.16)
project(manual_extrinsic_tuner LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(OpenCV REQUIRED COMPONENTS core imgproc highgui flann)

add_executable(manual_extrinsic_tuner
  src/manual_extrinsic_tuner.cpp
)

target_link_libraries(manual_extrinsic_tuner PRIVATE ${OpenCV_LIBS})
