cmake_minimum_required(VERSION 3.8)
project(g1_cmd_vel_bridge)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Threads REQUIRED)

option(
  G1_BRIDGE_WITH_SDK2
  "Compile the optional Unitree SDK2 G1 LocoClient adapter"
  OFF
)
option(
  G1_CMD_VEL_BRIDGE_WITH_UNITREE_SDK2
  "Deprecated alias for G1_BRIDGE_WITH_SDK2"
  OFF
)
if(G1_CMD_VEL_BRIDGE_WITH_UNITREE_SDK2)
  message(WARNING
    "G1_CMD_VEL_BRIDGE_WITH_UNITREE_SDK2 is deprecated; use G1_BRIDGE_WITH_SDK2")
  set(G1_BRIDGE_WITH_SDK2 ON)
endif()
set(
  UNITREE_SDK2_ROOT "" CACHE PATH
  "Path to an inspected Unitree SDK2 source tree"
)

add_executable(g1_cmd_vel_bridge_node
  src/g1_cmd_vel_bridge.cpp
  src/g1_motion_client.cpp
)
target_include_directories(g1_cmd_vel_bridge_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(g1_cmd_vel_bridge_node
  geometry_msgs
  rcl_interfaces
  rclcpp
  std_msgs
)

if(G1_BRIDGE_WITH_SDK2)
  if(NOT UNITREE_SDK2_ROOT)
    message(FATAL_ERROR
      "G1_BRIDGE_WITH_SDK2=ON requires UNITREE_SDK2_ROOT")
  endif()

  set(UNITREE_SDK2_INCLUDE_DIR "${UNITREE_SDK2_ROOT}/include")
  set(UNITREE_SDK2_LIBRARY
    "${UNITREE_SDK2_ROOT}/lib/${CMAKE_SYSTEM_PROCESSOR}/libunitree_sdk2.a")
  set(UNITREE_SDK2_DDS_LIBRARY_DIR
    "${UNITREE_SDK2_ROOT}/thirdparty/lib/${CMAKE_SYSTEM_PROCESSOR}")
  set(UNITREE_SDK2_DDS_INCLUDE_DIR
    "${UNITREE_SDK2_ROOT}/thirdparty/include")
  set(UNITREE_SDK2_DDSCXX_INCLUDE_DIR
    "${UNITREE_SDK2_DDS_INCLUDE_DIR}/ddscxx")
  set(UNITREE_SDK2_DDSC_LIBRARY
    "${UNITREE_SDK2_DDS_LIBRARY_DIR}/libddsc.so")
  set(UNITREE_SDK2_DDSCXX_LIBRARY
    "${UNITREE_SDK2_DDS_LIBRARY_DIR}/libddscxx.so")

  foreach(required_path
      "${UNITREE_SDK2_INCLUDE_DIR}/unitree/robot/g1/loco/g1_loco_client.hpp"
      "${UNITREE_SDK2_DDSCXX_INCLUDE_DIR}/dds/dds.hpp"
      "${UNITREE_SDK2_LIBRARY}"
      "${UNITREE_SDK2_DDSC_LIBRARY}"
      "${UNITREE_SDK2_DDSCXX_LIBRARY}")
    if(NOT EXISTS "${required_path}")
      message(FATAL_ERROR "Required Unitree SDK2 file not found: ${required_path}")
    endif()
  endforeach()

  add_library(g1_bridge_unitree_sdk2 STATIC IMPORTED)
  set_target_properties(g1_bridge_unitree_sdk2 PROPERTIES
    IMPORTED_LOCATION "${UNITREE_SDK2_LIBRARY}"
    INTERFACE_INCLUDE_DIRECTORIES
      "${UNITREE_SDK2_INCLUDE_DIR};${UNITREE_SDK2_DDS_INCLUDE_DIR};${UNITREE_SDK2_DDSCXX_INCLUDE_DIR}"
  )
  target_link_libraries(g1_bridge_unitree_sdk2 INTERFACE
    "${UNITREE_SDK2_DDSCXX_LIBRARY}"
    "${UNITREE_SDK2_DDSC_LIBRARY}"
    Threads::Threads
  )

  target_compile_definitions(g1_cmd_vel_bridge_node PRIVATE
    G1_CMD_VEL_BRIDGE_HAS_UNITREE_SDK2=1)
  target_link_libraries(g1_cmd_vel_bridge_node g1_bridge_unitree_sdk2)
  # ROS setup files put the system CycloneDDS directory in LD_LIBRARY_PATH.
  # Unitree's ddscxx must load the matching ddsc shipped in the same SDK tree,
  # so use a target-local DT_RPATH for this optional SDK2 binary.
  target_link_options(g1_cmd_vel_bridge_node PRIVATE "-Wl,--disable-new-dtags")
  set_property(TARGET g1_cmd_vel_bridge_node APPEND PROPERTY
    BUILD_RPATH "${UNITREE_SDK2_DDS_LIBRARY_DIR}")
  set_property(TARGET g1_cmd_vel_bridge_node APPEND PROPERTY
    INSTALL_RPATH "${UNITREE_SDK2_DDS_LIBRARY_DIR}")

  add_executable(g1_sdk2_direct_velocity_test
    src/g1_sdk2_direct_velocity_test.cpp
  )
  ament_target_dependencies(g1_sdk2_direct_velocity_test
    rcl_interfaces
    rclcpp
  )
  target_link_libraries(g1_sdk2_direct_velocity_test g1_bridge_unitree_sdk2)
  target_link_options(g1_sdk2_direct_velocity_test PRIVATE "-Wl,--disable-new-dtags")
  set_property(TARGET g1_sdk2_direct_velocity_test APPEND PROPERTY
    BUILD_RPATH "${UNITREE_SDK2_DDS_LIBRARY_DIR}")
  set_property(TARGET g1_sdk2_direct_velocity_test APPEND PROPERTY
    INSTALL_RPATH "${UNITREE_SDK2_DDS_LIBRARY_DIR}")
  install(TARGETS g1_sdk2_direct_velocity_test
    DESTINATION lib/${PROJECT_NAME}
  )
  message(STATUS "Unitree SDK2 adapter enabled from: ${UNITREE_SDK2_ROOT}")
else()
  message(STATUS "Unitree SDK2 adapter not linked; mock and sdk2 dry-run remain available")
endif()

install(TARGETS g1_cmd_vel_bridge_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)
install(FILES README.md DESTINATION share/${PROJECT_NAME})

ament_package()
