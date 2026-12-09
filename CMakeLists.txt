cmake_minimum_required(VERSION 3.22)
project(rcs_linux VERSION 0.4.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(RCS_ENABLE_IGH "Enable Linux IgH EtherCAT master backend" OFF)
option(RCS_ENABLE_COMM "Enable ZeroMQ + Protobuf communication gateway" OFF)
option(RCS_ENABLE_RUCKIG "Enable Ruckig library for FirmwareRuckig mode (fallback C2 tracker when OFF)" OFF)
option(RCS_BUILD_EXAMPLES "Build site-specific lower-layer C++ API examples" ON)
option(RCS_BUILD_TESTS "Build offline unit tests" ON)

find_package(Threads REQUIRED)

find_package(yaml-cpp CONFIG QUIET)
if(NOT yaml-cpp_FOUND)
  find_package(PkgConfig REQUIRED)
  pkg_check_modules(YAML_CPP REQUIRED IMPORTED_TARGET yaml-cpp)
  set(RCS_YAML_TARGET PkgConfig::YAML_CPP)
elseif(TARGET yaml-cpp::yaml-cpp)
  set(RCS_YAML_TARGET yaml-cpp::yaml-cpp)
else()
  set(RCS_YAML_TARGET yaml-cpp)
endif()

# 100% reusable, site-agnostic lower-layer library (zero site YAML or hardcoded cell parameters).
add_library(rcs_core STATIC
  core/config/watchdog_config.cpp
  hardware/igh_master.cpp
  hardware/config/ethercat_config.cpp
  communication/rcs_server.cpp
  communication/telemetry_udp.cpp
  communication/config/comm_config.cpp
  modules/arm/arm_drive.cpp
  modules/arm/arm_motion.cpp
  modules/arm/arm_controller.cpp
  modules/arm/arm_api.cpp
  modules/arm/config/arm_config.cpp
  modules/gripper/gripper_drive.cpp
  modules/gripper/gripper_controller.cpp
  modules/gripper/gripper_api.cpp
  modules/gripper/config/gripper_config.cpp
  modules/runtime/site_config.cpp
  modules/runtime/robot_runtime.cpp
)
target_include_directories(rcs_core PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
)
target_link_libraries(rcs_core PUBLIC
  Threads::Threads
  ${RCS_YAML_TARGET}
)
target_compile_options(rcs_core PRIVATE
  -Wall
  -Wextra
  -Wpedantic
  -Wshadow
)
target_compile_definitions(rcs_core PUBLIC
  $<$<CONFIG:Debug>:EIGEN_RUNTIME_NO_MALLOC>
  RCS_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
)

if(RCS_ENABLE_RUCKIG)
  find_package(ruckig REQUIRED)
  target_link_libraries(rcs_core PUBLIC ruckig::ruckig)
  target_compile_definitions(rcs_core PUBLIC RCS_ENABLE_RUCKIG=1)
endif()

if(RCS_ENABLE_IGH)
  if(NOT UNIX OR APPLE)
    message(FATAL_ERROR "RCS_ENABLE_IGH requires Linux with IgH EtherCAT (libethercat).")
  endif()
  find_library(ETHERCAT_LIBRARY ethercat REQUIRED)
  find_path(ETHERCAT_INCLUDE_DIR ecrt.h REQUIRED)
  target_include_directories(rcs_core PUBLIC ${ETHERCAT_INCLUDE_DIR})
  target_link_libraries(rcs_core PUBLIC ${ETHERCAT_LIBRARY})
  target_compile_definitions(rcs_core PUBLIC RCS_ENABLE_IGH=1)
endif()

if(RCS_ENABLE_COMM)
  find_package(Protobuf REQUIRED)
  find_package(PkgConfig REQUIRED)
  pkg_check_modules(LIBZMQ REQUIRED IMPORTED_TARGET libzmq)

  set(RCS_PROTO_DIR ${CMAKE_CURRENT_SOURCE_DIR}/proto)
  set(RCS_PROTO_GEN_DIR ${CMAKE_CURRENT_BINARY_DIR}/generated)
  file(MAKE_DIRECTORY ${RCS_PROTO_GEN_DIR})

  set(RCS_PROTO_NAMES
    common
    arm
    sensors
    peripherals
    rpc
  )

  if(TARGET protobuf::protoc)
    set(RCS_PROTOC_EXE protobuf::protoc)
  else()
    set(RCS_PROTOC_EXE ${Protobuf_PROTOC_EXECUTABLE})
  endif()

  set(RCS_PROTO_FILES)
  foreach(PROTO_NAME IN LISTS RCS_PROTO_NAMES)
    list(APPEND RCS_PROTO_FILES "${RCS_PROTO_DIR}/${PROTO_NAME}.proto")
  endforeach()

  set(RCS_PROTO_SRCS)
  set(RCS_PROTO_HDRS)
  foreach(PROTO_NAME IN LISTS RCS_PROTO_NAMES)
    set(PROTO_FILE "${RCS_PROTO_DIR}/${PROTO_NAME}.proto")
    set(GEN_SRC "${RCS_PROTO_GEN_DIR}/${PROTO_NAME}.pb.cc")
    set(GEN_HDR "${RCS_PROTO_GEN_DIR}/${PROTO_NAME}.pb.h")
    add_custom_command(
      OUTPUT ${GEN_SRC} ${GEN_HDR}
      COMMAND ${RCS_PROTOC_EXE}
        -I ${RCS_PROTO_DIR}
        --cpp_out=${RCS_PROTO_GEN_DIR}
        ${PROTO_FILE}
      DEPENDS ${RCS_PROTO_FILES}
      COMMENT "Generating Protobuf C++ bindings for ${PROTO_NAME}.proto"
      VERBATIM
    )
    list(APPEND RCS_PROTO_SRCS ${GEN_SRC})
    list(APPEND RCS_PROTO_HDRS ${GEN_HDR})
  endforeach()

  add_library(rcs_proto STATIC ${RCS_PROTO_SRCS} ${RCS_PROTO_HDRS})
  target_link_libraries(rcs_proto PUBLIC protobuf::libprotobuf)
  target_include_directories(rcs_proto PUBLIC ${RCS_PROTO_GEN_DIR})

  target_link_libraries(rcs_core PUBLIC rcs_proto PkgConfig::LIBZMQ)
  target_compile_definitions(rcs_core PUBLIC RCS_ENABLE_COMM=1)
endif()

# Shared rcs_server/main.cpp bound to each site package (one-click runnable in CLion;
# editing <site>/config/*.yaml never triggers C++ recompilation).
add_executable(lab_rcs_server rcs_server/main.cpp)
target_link_libraries(lab_rcs_server PRIVATE rcs_core)
target_compile_options(lab_rcs_server PRIVATE -Wall -Wextra -Wpedantic -Wshadow)
target_compile_definitions(lab_rcs_server PRIVATE RCS_DEFAULT_SITE_DIR="arm_laboratory")

add_executable(chengjian_rcs_server rcs_server/main.cpp)
target_link_libraries(chengjian_rcs_server PRIVATE rcs_core)
target_compile_options(chengjian_rcs_server PRIVATE -Wall -Wextra -Wpedantic -Wshadow)
target_compile_definitions(chengjian_rcs_server PRIVATE RCS_DEFAULT_SITE_DIR="arm_chengjian")

# Site-specific standalone C++ API examples (one-click runnable in CLion).
if(RCS_BUILD_EXAMPLES)
  set(LAB_EXAMPLES
    01_read_state
    02_ptp_motion
    03_override_ruckig
    04_streaming_rt
    05_offline_trajectory
    06_ring_buffer
  )
  foreach(EX_NAME IN LISTS LAB_EXAMPLES)
    add_executable(lab_${EX_NAME} arm_laboratory/examples/${EX_NAME}.cpp)
    target_link_libraries(lab_${EX_NAME} PRIVATE rcs_core)
    target_compile_options(lab_${EX_NAME} PRIVATE -Wall -Wextra -Wpedantic -Wshadow)
  endforeach()

  set(CHENGJIAN_EXAMPLES
    01_read_state
    02_ptp_motion
  )
  foreach(EX_NAME IN LISTS CHENGJIAN_EXAMPLES)
    add_executable(chengjian_${EX_NAME} arm_chengjian/examples/${EX_NAME}.cpp)
    target_link_libraries(chengjian_${EX_NAME} PRIVATE rcs_core)
    target_compile_options(chengjian_${EX_NAME} PRIVATE -Wall -Wextra -Wpedantic -Wshadow)
  endforeach()
endif()

if(RCS_BUILD_TESTS)
  enable_testing()

  set(RCS_TEST_TARGETS
    test_core
    test_arm_sim
    test_arm_features
    test_drive_and_motion
    test_gripper_sim
    test_comm_and_hal
    test_config_and_telemetry
    test_arm_api_and_runtime
  )

  foreach(TEST_NAME IN LISTS RCS_TEST_TARGETS)
    add_executable(${TEST_NAME} tests/${TEST_NAME}.cpp)
    target_link_libraries(${TEST_NAME} PRIVATE rcs_core)
    target_compile_options(${TEST_NAME} PRIVATE -Wall -Wextra -Wpedantic -Wshadow)
    target_compile_definitions(${TEST_NAME} PRIVATE
      EIGEN_RUNTIME_NO_MALLOC
    )
    add_test(NAME ${TEST_NAME} COMMAND ${TEST_NAME})
  endforeach()
endif()
