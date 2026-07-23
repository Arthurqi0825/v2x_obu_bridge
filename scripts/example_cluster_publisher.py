#!/usr/bin/env python
from __future__ import print_function

import math

import rospy

from sensor_msgs.msg import NavSatFix, NavSatStatus
from v2x_obu_bridge.msg import V2XPosition


class ExamplePositionPublisher(object):
    def __init__(self):
        self.latitude = float(rospy.get_param("~latitude_deg", 31.2304))
        self.longitude = float(rospy.get_param("~longitude_deg", 121.4737))
        self.altitude = float(rospy.get_param("~altitude_m", 4.0))
        self.speed = float(rospy.get_param("~speed_mps", 5.0))
        self.heading = float(rospy.get_param("~heading_deg", 90.0))
        self.rate_hz = float(rospy.get_param("~rate", 10.0))

        self.publisher = rospy.Publisher(
            "/v2x/tx/position", V2XPosition, queue_size=20
        )
        self.timer = rospy.Timer(
            rospy.Duration(1.0 / self.rate_hz), self.publish
        )

    def publish(self, _event):
        message = V2XPosition()
        message.header.stamp = rospy.Time.now()
        message.header.frame_id = "enu"
        message.child_frame_id = "base_link"
        message.fix_type = 3
        message.differential_solution = True
        message.carrier_solution = 2
        message.satellites = 18
        message.height_msl = self.altitude
        message.pdop = 0.8
        message.velocity_accuracy_mps = 0.05
        message.lla.header.stamp = message.header.stamp
        message.lla.header.frame_id = "wgs84"
        message.lla.status.status = NavSatStatus.STATUS_FIX
        message.lla.status.service = NavSatStatus.SERVICE_GPS
        message.lla.latitude = self.latitude
        message.lla.longitude = self.longitude
        message.lla.altitude = self.altitude
        message.lla.position_covariance = [
            0.04, 0.0, 0.0,
            0.0, 0.04, 0.0,
            0.0, 0.0, 0.09,
        ]
        message.lla.position_covariance_type = (
            NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        )

        yaw = math.radians(self.heading)
        message.velocity.x = self.speed * math.cos(yaw)
        message.velocity.y = self.speed * math.sin(yaw)
        message.velocity.z = 0.0
        message.orientation.x = 0.0
        message.orientation.y = 0.0
        message.orientation.z = math.sin(yaw / 2.0)
        message.orientation.w = math.cos(yaw / 2.0)
        self.publisher.publish(message)


if __name__ == "__main__":
    rospy.init_node("example_cluster_publisher")
    ExamplePositionPublisher()
    rospy.loginfo("Publishing V2XPosition messages")
    rospy.spin()
