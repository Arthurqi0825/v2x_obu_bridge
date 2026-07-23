# One GNSS raw-measurement epoch for V2X exchange.
std_msgs/Header header
string sender_id
string device_uid
uint64 session_id
uint32 sequence
time send_time
time receive_time
uint32 gnss_week
float64 tow_sec
GnssObservation[] observations
