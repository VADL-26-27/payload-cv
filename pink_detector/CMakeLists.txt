cmake_minimum_required(VERSION 3.16)
project(pink_detector CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(OpenCV REQUIRED)
set(PINK_CV_MODULES core imgproc imgcodecs highgui videoio)
if(OpenCV_VERSION_MAJOR GREATER_EQUAL 5)
  # OpenCV 5 split calib3d: contour/shape functions + undistortPoints/projectPoints -> geometry,
  # calibrateCamera -> calib, findChessboardCorners -> objdetect.
  list(APPEND PINK_CV_MODULES geometry calib objdetect)
else()
  list(APPEND PINK_CV_MODULES calib3d)
endif()
find_package(OpenCV REQUIRED COMPONENTS ${PINK_CV_MODULES})

add_library(pink_detector pink_detector.cpp)
target_include_directories(pink_detector PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(pink_detector PUBLIC ${OpenCV_LIBS})

add_executable(pink_detect main.cpp)
target_link_libraries(pink_detect PRIVATE pink_detector)

# Camera calibration tool: writes the YAML file used by `pink_detect --calib`.
add_executable(calibrate calibrate.cpp)
target_link_libraries(calibrate PRIVATE pink_detector)
