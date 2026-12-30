cmake_minimum_required(VERSION 3.21)
project(ev3_world LANGUAGES C CXX)
set(HAKONIWA_ROBOT_RUNTIME_ROOT "" CACHE PATH "Robot Runtime source")
# Imported targets are visible below the directory that finds them: find them here
set(CMAKE_FIND_PACKAGE_TARGETS_GLOBAL ON)
# The Endpoint can be a shared library in another prefix: installed files keep its place
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH ON)
set(MUJOCO_ROOT "" CACHE PATH "MuJoCo SDK root (include/, lib/)")
file(READ "${HAKONIWA_ROBOT_RUNTIME_ROOT}/MUJOCO_VERSION.txt" mujoco_version)
string(STRIP "${mujoco_version}" mujoco_version)
find_library(EV3_MUJOCO_LIBRARY NAMES "mujoco.${mujoco_version}" "libmujoco.so.${mujoco_version}"
  PATHS "${MUJOCO_ROOT}/lib" REQUIRED NO_DEFAULT_PATH)
add_library(mujoco::mujoco UNKNOWN IMPORTED)
set_target_properties(mujoco::mujoco PROPERTIES IMPORTED_LOCATION "${EV3_MUJOCO_LIBRARY}"
  INTERFACE_INCLUDE_DIRECTORIES "${MUJOCO_ROOT}/include")
option(EV3_CLICK_WINDOW "Build the EV3 click window" ON)
find_package(Threads REQUIRED)
add_subdirectory("${HAKONIWA_ROBOT_RUNTIME_ROOT}" runtime EXCLUDE_FROM_ALL)
add_subdirectory("${HAKONIWA_MUJOCO_ROBOTS_ROOT}/src/physics" offscreen EXCLUDE_FROM_ALL)
find_package(hakoniwa_pdu_endpoint CONFIG REQUIRED)
# A system JSON package can also expose older Endpoint headers. Use the
# headers that came with the linked archive, including in the window targets.
get_target_property(endpoint_headers hakoniwa_pdu_endpoint::hakoniwa_pdu_endpoint INTERFACE_INCLUDE_DIRECTORIES)
include("${HAKONIWA_ROBOT_RUNTIME_ROOT}/cmake/HakoniwaRobotRuntimeStatePublishers.cmake")
# The same library with the composition of this robot
foreach(property SOURCES COMPILE_DEFINITIONS INCLUDE_DIRECTORIES LINK_LIBRARIES BUILD_RPATH)
  get_target_property(standard_${property} hakoniwa_robot_runtime ${property})
endforeach()
list(REMOVE_ITEM standard_SOURCES "${HAKO_RUNTIME_EMBEDDED_CREATE_SOURCE}")
set(runtime_definitions ${standard_COMPILE_DEFINITIONS} ${HAKO_RUNTIME_PLANT_DIRECTIVE_DEFINE}=1)
hakoniwa_robot_runtime_add_state_publishers(state_publishers
  PDU_TYPES_DIR "${HAKONIWA_PDU_TYPES_DIR}" DEFINITIONS ${runtime_definitions})
add_library(ev3_click OBJECT create.cpp cargo.cpp click_io.cpp)
set_target_properties(ev3_click PROPERTIES POSITION_INDEPENDENT_CODE ON
  CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN ON)
target_compile_features(ev3_click PRIVATE cxx_std_20)
target_compile_definitions(ev3_click PRIVATE ${runtime_definitions})
target_include_directories(ev3_click PRIVATE "${HAKO_RUNTIME_INCLUDE_DIR}" "${HAKONIWA_PDU_TYPES_DIR}")
target_include_directories(ev3_click SYSTEM BEFORE PRIVATE ${endpoint_headers})
target_link_libraries(ev3_click PRIVATE hako-offscreen-renderer ${standard_LINK_LIBRARIES}
  hakoniwa_pdu_endpoint::hakoniwa_pdu_endpoint)
add_library(ev3_world SHARED ${standard_SOURCES} ${HAKO_RUNTIME_PLANT_DIRECTIVE_MANIFEST_SOURCES}
  "${HAKONIWA_SENSOR_ADAPTER_ROOT}/src/host/implementation_loader.cpp"
  "${HAKONIWA_SENSOR_ADAPTER_ROOT}/src/reference/reference_implementation.cpp")
target_compile_features(ev3_world PRIVATE cxx_std_20)
target_compile_definitions(ev3_world PRIVATE ${runtime_definitions})
target_include_directories(ev3_world PRIVATE ${standard_INCLUDE_DIRECTORIES} "${HAKONIWA_PDU_TYPES_DIR}")
target_include_directories(ev3_world SYSTEM BEFORE PRIVATE ${endpoint_headers})
target_link_libraries(ev3_world PRIVATE ev3_click state_publishers ${standard_LINK_LIBRARIES}
  hakoniwa_pdu_endpoint::hakoniwa_pdu_endpoint ${CMAKE_DL_LIBS})
set_target_properties(ev3_world PROPERTIES OUTPUT_NAME hakoniwa_robot_runtime BUILD_RPATH "${standard_BUILD_RPATH}"
  INSTALL_RPATH "${standard_BUILD_RPATH}" CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN ON)

# Static dependencies can bring their own default-visible symbols.
if(APPLE)
  target_link_options(ev3_world PRIVATE
    "LINKER:-exported_symbol,_hako_robot_runtime_*"
    "LINKER:-exported_symbol,__ZN8hakoniwa13robot_runtime8embedded30register_sensor_implementation*")
elseif(UNIX)
  set(exports "${CMAKE_CURRENT_BINARY_DIR}/exports.map")
  file(WRITE "${exports}" "{ global: hako_robot_runtime_*;
    _ZN8hakoniwa13robot_runtime8embedded30register_sensor_implementation*; local: *; };\n")
  target_link_options(ev3_world PRIVATE "LINKER:--version-script=${exports}")
endif()

if(EV3_CLICK_WINDOW)
  add_subdirectory("${HAKONIWA_MUJOCO_ROBOTS_ROOT}/src/mujoco-common" window EXCLUDE_FROM_ALL)
  add_executable(ev3-robot-window window.cpp)
  target_link_libraries(ev3-robot-window PRIVATE hako-pdu-positions)
  set_target_properties(ev3-robot-window PROPERTIES INSTALL_RPATH "${MUJOCO_ROOT}/lib")
  install(TARGETS ev3-robot-window RUNTIME DESTINATION bin)
endif()
install(TARGETS ev3_world LIBRARY DESTINATION lib)
install(DIRECTORY link/ DESTINATION share/ev3-click FILES_MATCHING PATTERN "*.json")

include(CTest)
set(EV3_MANIFEST "" CACHE FILEPATH "EV3 transporter manifest for the physics test")
if(BUILD_TESTING)
  add_executable(test_cargo tests/test_cargo.cpp cargo.cpp click_io.cpp)
  target_compile_features(test_cargo PRIVATE cxx_std_20)
  target_compile_definitions(test_cargo PRIVATE ${runtime_definitions})
  target_include_directories(test_cargo PRIVATE . "${HAKO_RUNTIME_INCLUDE_DIR}" "${HAKONIWA_PDU_TYPES_DIR}")
  target_include_directories(test_cargo SYSTEM BEFORE PRIVATE ${endpoint_headers})
  target_link_libraries(test_cargo PRIVATE mujoco::mujoco nlohmann_json::nlohmann_json
    hakoniwa_pdu_endpoint::hakoniwa_pdu_endpoint Threads::Threads)
  add_test(NAME cargo COMMAND test_cargo "${CMAKE_CURRENT_SOURCE_DIR}/link" "${CMAKE_CURRENT_BINARY_DIR}/cargo-test")
  if(EV3_MANIFEST)
    find_package(Python3 REQUIRED COMPONENTS Interpreter)
    add_test(NAME world_physics COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_world.py"
      "$<TARGET_FILE:ev3_world>" "${EV3_MANIFEST}" "${CMAKE_CURRENT_BINARY_DIR}/physics-test" --physics)
    add_test(NAME world COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_world.py"
      "$<TARGET_FILE:ev3_world>" "${EV3_MANIFEST}" "${CMAKE_CURRENT_BINARY_DIR}/world-test")
    add_test(NAME world_udp COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_world.py"
      "$<TARGET_FILE:ev3_world>" "${EV3_MANIFEST}" "${CMAKE_CURRENT_BINARY_DIR}/udp-test" --udp)
  endif()
endif()
