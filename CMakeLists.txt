cmake_minimum_required(VERSION 3.22)
project(rcs_linux VERSION 0.2.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(RCS_ENABLE_IGH "Enable Linux IgH EtherCAT master backend" OFF)
option(RCS_ENABLE_COMM "Enable ZeroMQ + Protobuf communication gateway" OFF)
option(RCS_ENABLE_RUCKIG "Enable Ruckig library for FirmwareRuckig mode (fallback C2 tracker when OFF)" OFF)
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

add_library(rcs_core STATIC
  src/app/config_loader.cpp
  src/comm/rcs_server.cpp
  src/comm/telemetry_udp.cpp
  src/hal/igh_master.cpp
  src/modules/arm/arm_drive.cpp
  src/modules/arm/arm_motion.cpp
  src/modules/arm/arm_controller.cpp
  src/modules/gripper/gripper_drive.cpp
  src/modules/gripper/gripper_controller.cpp
)
target_include_directories(rcs_core PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/src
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

add_executable(rcs_node
  src/app/main.cpp
)
target_link_libraries(rcs_node PRIVATE rcs_core)
target_compile_options(rcs_node PRIVATE -Wall -Wextra -Wpedantic -Wshadow)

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
  )

  foreach(TEST_NAME IN LISTS RCS_TEST_TARGETS)
    add_executable(${TEST_NAME} tests/${TEST_NAME}.cpp)
    target_link_libraries(${TEST_NAME} PRIVATE rcs_core)
    target_compile_options(${TEST_NAME} PRIVATE -Wall -Wextra -Wpedantic -Wshadow)
    target_compile_definitions(${TEST_NAME} PRIVATE
      EIGEN_RUNTIME_NO_MALLOC
      RCS_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
    )
    add_test(NAME ${TEST_NAME} COMMAND ${TEST_NAME})
  endforeach()
endif()
