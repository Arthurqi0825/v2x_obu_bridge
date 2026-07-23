#!/usr/bin/env python
import binascii

import rospy

from v2x_obu_bridge.msg import V2XFrame


def parse_payload():
    hex_payload = rospy.get_param("~hex_payload", "")
    if hex_payload:
        try:
            return binascii.unhexlify("".join(hex_payload.split()))
        except (TypeError, binascii.Error) as exc:
            raise ValueError("invalid ~hex_payload: {}".format(exc))
    return rospy.get_param("~text", "hello-from-ros").encode("utf-8")


if __name__ == "__main__":
    rospy.init_node("example_v2x_publisher")
    topic = rospy.get_param("~topic", "/v2x/tx/raw")
    device_id = rospy.get_param("~device_id", "upper_computer")
    message_type = rospy.get_param("~message_type", "test")
    rate_hz = float(rospy.get_param("~rate", 1.0))
    payload = parse_payload()
    publisher = rospy.Publisher(topic, V2XFrame, queue_size=10)
    rate = rospy.Rate(rate_hz)
    sequence = 0

    rospy.sleep(0.5)
    while not rospy.is_shutdown():
        frame = V2XFrame()
        frame.header.stamp = rospy.Time.now()
        frame.header.frame_id = device_id
        frame.sequence = sequence
        frame.device_id = device_id
        frame.message_type = message_type
        frame.payload = list(bytearray(payload))
        publisher.publish(frame)
        rospy.loginfo("Published seq=%d, bytes=%d to %s", sequence, len(payload), topic)
        sequence = (sequence + 1) & 0xFFFFFFFF
        rate.sleep()
