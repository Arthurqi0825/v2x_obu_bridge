#!/usr/bin/env python
from __future__ import print_function

import re
import struct

import roslib.message
import rospy

from v2x_obu_bridge.msg import V2XSerializedRos


DEFAULT_TOPICS = [
    "/ublox_driver/ephem",
    "/ublox_driver/glo_ephem",
    "/ublox_driver/iono_params",
    "/ublox_driver/time_pulse_info",
]


class SerializedRosAdapter(object):
    """Transport optional GNSS ROS types without compile-time dependencies."""

    def __init__(self):
        self.input_topics = rospy.get_param("~input_topics", DEFAULT_TOPICS)
        self.tx_topic = rospy.get_param(
            "~tx_topic", "/v2x/tx/serialized_ros"
        )
        self.rx_topic = rospy.get_param(
            "~rx_topic", "/v2x/rx/serialized_ros"
        )
        self.output_prefix = rospy.get_param(
            "~output_prefix", "/v2x/remote"
        ).rstrip("/")
        self.tx_publisher = rospy.Publisher(
            self.tx_topic, V2XSerializedRos, queue_size=50
        )
        self.output_publishers = {}
        self.source_subscribers = [
            rospy.Subscriber(topic, rospy.AnyMsg, self.on_source, topic)
            for topic in self.input_topics
        ]
        self.rx_subscriber = rospy.Subscriber(
            self.rx_topic, V2XSerializedRos, self.on_received, queue_size=50
        )

    def on_source(self, source, source_topic):
        connection = getattr(source, "_connection_header", {}) or {}
        ros_type = connection.get("type", "")
        md5sum = connection.get("md5sum", "")
        payload = getattr(source, "_buff", b"")
        if not ros_type or not payload:
            rospy.logwarn_throttle(
                5.0, "Cannot serialize source topic %s", source_topic
            )
            return

        output = V2XSerializedRos()
        output.header.stamp = rospy.Time.now()
        output.source_topic = source_topic
        output.ros_type = ros_type
        output.md5sum = md5sum
        output.payload = list(bytearray(payload))
        self.tx_publisher.publish(output)

    def on_received(self, wrapped):
        message_class = roslib.message.get_message_class(wrapped.ros_type)
        if message_class is None:
            rospy.logwarn_throttle(
                5.0,
                "ROS type %s is unavailable; keeping it on %s",
                wrapped.ros_type,
                self.rx_topic,
            )
            return
        expected_md5 = getattr(message_class, "_md5sum", "")
        if wrapped.md5sum and expected_md5 != wrapped.md5sum:
            rospy.logerr(
                "MD5 mismatch for %s: received=%s local=%s",
                wrapped.ros_type,
                wrapped.md5sum,
                expected_md5,
            )
            return

        message = message_class()
        message.deserialize(self._bytes(wrapped.payload))
        output_topic = self.output_prefix + self._safe_topic(
            wrapped.source_topic
        )
        publisher_key = (output_topic, wrapped.ros_type)
        publisher = self.output_publishers.get(publisher_key)
        if publisher is None:
            publisher = rospy.Publisher(
                output_topic, message_class, queue_size=50
            )
            self.output_publishers[publisher_key] = publisher
        publisher.publish(message)

    @staticmethod
    def _safe_topic(source_topic):
        normalized = "/" + source_topic.strip("/")
        return re.sub(r"[^A-Za-z0-9_/]", "_", normalized)

    @staticmethod
    def _bytes(values):
        values = bytearray(values)
        return struct.pack("!%dB" % len(values), *values)


if __name__ == "__main__":
    rospy.init_node("serialized_ros_adapter")
    adapter = SerializedRosAdapter()
    rospy.loginfo(
        "Forwarding optional GNSS topics %s; remote prefix=%s",
        adapter.input_topics,
        adapter.output_prefix,
    )
    rospy.spin()
