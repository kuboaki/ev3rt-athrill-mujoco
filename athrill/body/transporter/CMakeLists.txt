cmake_minimum_required(VERSION 3.21)
project(ev3_transporter CXX)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(HAKONIWA_SENSOR_ADAPTER_ROOT "" CACHE PATH "hakoniwa-sensor-adapter source")
set(HAKONIWA_SENSOR_ADAPTER_AIRSIM_ROOT "" CACHE PATH "hakoniwa-sensor-adapter-airsim source")
set(HAKONIWA_SENSOR_LIBRARY "" CACHE FILEPATH "Shared library of the implementation hakoniwa")
set(EV3_LIBRARIES_DIR "${CMAKE_CURRENT_BINARY_DIR}/libraries" CACHE PATH "Sensor library output directory")

if(NOT EXISTS "${HAKONIWA_SENSOR_LIBRARY}")
  message(FATAL_ERROR "Set HAKONIWA_SENSOR_LIBRARY to the shared library of the implementation hakoniwa")
endif()

list(APPEND CMAKE_MODULE_PATH "${HAKONIWA_SENSOR_ADAPTER_ROOT}/cmake")
include(HakoniwaSensorAdapterImplementationLibrary)
add_subdirectory("${HAKONIWA_SENSOR_ADAPTER_AIRSIM_ROOT}" airsim EXCLUDE_FROM_ALL)
hakoniwa_sensor_adapter_add_implementation_library(airsim_library NAME airsim
    LIBRARIES hakoniwa_sensor_adapter_airsim)
set_target_properties(airsim_library PROPERTIES OUTPUT_NAME airsim SUFFIX .so
    LIBRARY_OUTPUT_DIRECTORY "${EV3_LIBRARIES_DIR}"
    LIBRARY_OUTPUT_DIRECTORY_RELEASE "${EV3_LIBRARIES_DIR}")
file(MAKE_DIRECTORY "${EV3_LIBRARIES_DIR}")
file(COPY_FILE "${HAKONIWA_SENSOR_LIBRARY}" "${EV3_LIBRARIES_DIR}/hakoniwa.so" ONLY_IF_DIFFERENT)
