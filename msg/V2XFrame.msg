# One transparent V2X/PC5 application frame.
# payload is kept binary-safe for ASN.1 UPER BSM or arbitrary test data.
std_msgs/Header header
uint32 sequence
string device_id
string message_type
uint8[] payload
string source_ip
uint16 source_port
