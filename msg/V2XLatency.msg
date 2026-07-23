# End-to-end timing result for one timestamp-enveloped V2X frame.
std_msgs/Header header
uint32 sequence
string sender_id
string sender_uid
string receiver_id
string receiver_uid
uint64 sender_session_id
time send_time
time receive_time
int64 latency_ns
float64 latency_ms
uint8[] payload
string source_ip
uint16 source_port
