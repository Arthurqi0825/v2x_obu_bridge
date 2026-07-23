#!/usr/bin/env python
import binascii

import rospy

from v2x_obu_bridge.msg import V2XFrame


def callback(frame):
    payload = bytearray(frame.payload)
    text = payload.decode("utf-8", errors="replace")
    rospy.loginfo(
        "RX device=%s seq=%d type=%s source=%s:%d bytes=%d text=%r hex=%s",
        frame.device_id,
        frame.sequence,
        frame.message_type,
        frame.source_ip,
        frame.source_port,
        len(payload),
        text,
        binascii.hexlify(payload).decode("ascii"),
    )


if __name__ == "__main__":
    rospy.init_node("example_v2x_subscriber")
    topic = rospy.get_param("~topic", "/v2x/rx/raw")
    rospy.Subscriber(topic, V2XFrame, callback, queue_size=100)
    rospy.loginfo("Listening on ROS topic %s", topic)
    rospy.spin()
