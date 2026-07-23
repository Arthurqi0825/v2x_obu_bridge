# Vehicle navigation state. LLA uses sensor_msgs/NavSatFix conventions.
std_msgs/Header header
string child_frame_id
string sender_id
string device_uid
uint64 session_id
uint32 sequence
time send_time
time receive_time
sensor_msgs/NavSatFix lla
geometry_msgs/Vector3 velocity
geometry_msgs/Quaternion orientation
