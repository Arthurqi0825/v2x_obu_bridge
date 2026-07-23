#!/usr/bin/env python
from __future__ import print_function

import math

import rospy
from sensor_msgs.msg import NavSatFix, NavSatStatus

from v2x_obu_bridge.msg import V2XPosition

try:
    from gnss_comm.msg import GnssPVTSolnMsg
except ImportError:
    GnssPVTSolnMsg = None


class ReceiverPvtAdapter(object):
    """Convert ublox_driver PVT output into the bridge's vehicle state."""

    def __init__(self):
        if GnssPVTSolnMsg is None:
            raise RuntimeError(
                "gnss_comm is required for /ublox_driver/receiver_pvt"
            )
        self.input_topic = rospy.get_param(
            "~input_topic", "/ublox_driver/receiver_pvt"
        )
        self.output_topic = rospy.get_param(
            "~output_topic", "/v2x/tx/position"
        )
        self.child_frame_id = rospy.get_param("~child_frame_id", "base_link")
        self.min_course_speed = float(
            rospy.get_param("~min_course_speed_mps", 0.2)
        )
        self.publisher = rospy.Publisher(
            self.output_topic, V2XPosition, queue_size=20
        )
        self.subscriber = rospy.Subscriber(
            self.input_topic, GnssPVTSolnMsg, self.on_pvt, queue_size=50
        )

    def on_pvt(self, pvt):
        now = rospy.Time.now()
        message = V2XPosition()
        message.header.stamp = now
        message.header.frame_id = "enu"
        message.child_frame_id = self.child_frame_id
        message.gnss_week = pvt.time.week
        message.gnss_tow_sec = pvt.time.tow
        message.fix_type = pvt.fix_type
        message.differential_solution = pvt.diff_soln
        message.carrier_solution = pvt.carr_soln
        message.satellites = pvt.num_sv
        message.height_msl = pvt.height_msl
        message.pdop = pvt.p_dop
        message.velocity_accuracy_mps = pvt.vel_acc

        message.lla.header.stamp = now
        message.lla.header.frame_id = "wgs84"
        message.lla.latitude = pvt.latitude
        message.lla.longitude = pvt.longitude
        message.lla.altitude = pvt.altitude
        message.lla.status.status = (
            NavSatStatus.STATUS_FIX
            if pvt.valid_fix
            else NavSatStatus.STATUS_NO_FIX
        )
        message.lla.status.service = (
            NavSatStatus.SERVICE_GPS
            | NavSatStatus.SERVICE_GLONASS
            | NavSatStatus.SERVICE_COMPASS
            | NavSatStatus.SERVICE_GALILEO
        )
        message.lla.position_covariance = [
            pvt.h_acc * pvt.h_acc,
            0.0,
            0.0,
            0.0,
            pvt.h_acc * pvt.h_acc,
            0.0,
            0.0,
            0.0,
            pvt.v_acc * pvt.v_acc,
        ]
        message.lla.position_covariance_type = (
            NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        )

        # ublox_driver is NED. Publish the ROS-facing state as ENU.
        message.velocity.x = pvt.vel_e
        message.velocity.y = pvt.vel_n
        message.velocity.z = -pvt.vel_d

        horizontal_speed = math.hypot(pvt.vel_e, pvt.vel_n)
        yaw = (
            math.atan2(pvt.vel_n, pvt.vel_e)
            if horizontal_speed >= self.min_course_speed
            else 0.0
        )
        # NAV-PVT has no body attitude. This quaternion is course over ground.
        message.orientation.x = 0.0
        message.orientation.y = 0.0
        message.orientation.z = math.sin(yaw * 0.5)
        message.orientation.w = math.cos(yaw * 0.5)
        self.publisher.publish(message)


if __name__ == "__main__":
    rospy.init_node("receiver_pvt_adapter")
    try:
        adapter = ReceiverPvtAdapter()
    except RuntimeError as exc:
        rospy.logfatal(str(exc))
        raise SystemExit(1)
    rospy.loginfo(
        "Forwarding %s -> %s",
        adapter.input_topic,
        adapter.output_topic,
    )
    rospy.spin()
