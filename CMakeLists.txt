cmake_minimum_required(VERSION 3.0.2)
project(v2x_obu_bridge)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  message_generation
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
)

generate_messages(
  DEPENDENCIES
  geometry_msgs
  sensor_msgs
  std_msgs
)

catkin_package(
  CATKIN_DEPENDS geometry_msgs message_runtime rospy sensor_msgs std_msgs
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
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
