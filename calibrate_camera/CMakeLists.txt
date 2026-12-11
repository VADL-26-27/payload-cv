cmake_minimum_required(VERSION 3.16)
project(calibrate_camera CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(OpenCV REQUIRED)
set(CALIB_CV_MODULES core imgproc imgcodecs highgui videoio)
if(OpenCV_VERSION_MAJOR GREATER_EQUAL 5)
  # OpenCV 5 split calib3d: calibrateCamera -> calib, findChessboardCorners -> objdetect,
  # projectPoints -> geometry.
  list(APPEND CALIB_CV_MODULES geometry calib objdetect)
else()
  list(APPEND CALIB_CV_MODULES calib3d)
endif()
find_package(OpenCV REQUIRED COMPONENTS ${CALIB_CV_MODULES})

# Camera calibration tool: writes the YAML file used by `pink_detect --calib`.
add_executable(calibrate_camera calibrate_camera.cpp)
target_link_libraries(calibrate_camera PRIVATE ${OpenCV_LIBS})
