cmake_minimum_required(VERSION 3.0.2)
project(v2x_obu_bridge)

add_compile_options(-std=c++11 -Wall -Wextra -Wpedantic)

find_package(OpenSSL REQUIRED)
find_package(Threads REQUIRED)
find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  message_generation
  roscpp
  rospy
  sensor_msgs
  std_msgs
)

add_message_files(
  FILES
  GnssObservation.msg
  V2XGnssRaw.msg
  V2XFrame.msg
  V2XLatency.msg
  V2XPosition.msg
  V2XSerializedRos.msg
  V2XTimeSyncStatus.msg
)

generate_messages(
  DEPENDENCIES
  geometry_msgs
  sensor_msgs
  std_msgs
)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES v2x_wire_protocol
  CATKIN_DEPENDS
    geometry_msgs
    message_runtime
    roscpp
    rospy
    sensor_msgs
    std_msgs
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${OPENSSL_INCLUDE_DIR}
)

add_library(v2x_wire_protocol
  src/wire_protocol.cpp
)
target_link_libraries(v2x_wire_protocol
  ${catkin_LIBRARIES}
)
add_dependencies(v2x_wire_protocol
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)

add_executable(obu_udp_bridge_cpp
  src/obu_udp_bridge_node.cpp
)
target_link_libraries(obu_udp_bridge_cpp
  v2x_wire_protocol
  ${catkin_LIBRARIES}
  ${OPENSSL_LIBRARIES}
  ${CMAKE_THREAD_LIBS_INIT}
)
add_dependencies(obu_udp_bridge_cpp
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)

catkin_install_python(PROGRAMS
  scripts/obu_udp_bridge.py
  scripts/gnss_comm_adapter.py
  scripts/serialized_ros_adapter.py
  scripts/receiver_pvt_adapter.py
  scripts/example_v2x_publisher.py
  scripts/example_v2x_subscriber.py
  scripts/example_cluster_publisher.py
  scripts/example_cluster_subscriber.py
  scripts/time_sync_monitor.py
  sample/scripts/manual_receiver_pvt_publisher.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(PROGRAMS
  scripts/configure_time_sync.sh
  scripts/record_v2x_bag.sh
  time_sync/ptp_host_slave.sh
  time_sync/ptp_obu_master.sh
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(TARGETS
  v2x_wire_protocol
  obu_udp_bridge_cpp
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)

install(DIRECTORY config launch sample time_sync
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
  USE_SOURCE_PERMISSIONS
)

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(test_wire_protocol
    test/test_wire_protocol.cpp
  )
  if(TARGET test_wire_protocol)
    target_link_libraries(test_wire_protocol
      v2x_wire_protocol
      ${catkin_LIBRARIES}
    )
    add_dependencies(test_wire_protocol
      ${${PROJECT_NAME}_EXPORTED_TARGETS}
      ${catkin_EXPORTED_TARGETS}
    )
  endif()
endif()
