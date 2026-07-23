#!/usr/bin/env python
from __future__ import print_function

import rospy

from v2x_obu_bridge.msg import V2XGnssRaw, V2XLatency, V2XPosition


def on_position(message):
    latency_ms = (
        message.receive_time.to_nsec() - message.send_time.to_nsec()
    ) / 1000000.0
    rospy.loginfo(
        "POSITION sender=%s uid=%s seq=%d lla=[%.8f, %.8f, %.3f] "
        "velocity_enu=[%.3f, %.3f, %.3f] attitude_xyzw=[%.3f, %.3f, %.3f, %.3f] "
        "demo_latency=(receive-send)=%.3f ms",
        message.sender_id,
        message.device_uid,
        message.sequence,
        message.lla.latitude,
        message.lla.longitude,
        message.lla.altitude,
        message.velocity.x,
        message.velocity.y,
        message.velocity.z,
        message.orientation.x,
        message.orientation.y,
        message.orientation.z,
        message.orientation.w,
        latency_ms,
    )


def on_latency(message):
    rospy.loginfo(
        "LATENCY sender=%s receiver=%s seq=%d %.3f ms",
        message.sender_id,
        message.receiver_id,
        message.sequence,
        message.latency_ms,
    )

def on_gnss_raw(message):
    latency_ms = (
        message.receive_time.to_nsec() - message.send_time.to_nsec()
    ) / 1000000.0
    rospy.loginfo(
        "GNSS_RAW sender=%s uid=%s seq=%d week=%d tow=%.3f satellites=%d "
        "demo_latency=(receive-send)=%.3f ms",
        message.sender_id,
        message.device_uid,
        message.sequence,
        message.gnss_week,
        message.tow_sec,
        len(message.observations),
        latency_ms,
    )


if __name__ == "__main__":
    rospy.init_node("example_cluster_subscriber")
    rospy.Subscriber(
        "/v2x/rx/position", V2XPosition, on_position, queue_size=100
    )
    rospy.Subscriber(
        "/v2x/rx/gnss_raw", V2XGnssRaw, on_gnss_raw, queue_size=100
    )
    rospy.Subscriber("/v2x/latency", V2XLatency, on_latency, queue_size=100)
    rospy.loginfo("Listening for unified V2X position messages")
    rospy.spin()
