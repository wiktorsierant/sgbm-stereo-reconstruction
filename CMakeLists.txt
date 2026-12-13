cmake_minimum_required(VERSION 3.20)
project(sgbm_stereo LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(OpenCV REQUIRED)

add_executable(sgbm_stereo
    src/main.cpp
    src/StereoReconstructor.cpp
    src/DisparityEvaluator.cpp
    src/UncalibratedRectifier.cpp
)

target_include_directories(sgbm_stereo PRIVATE include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(sgbm_stereo PRIVATE ${OpenCV_LIBS})