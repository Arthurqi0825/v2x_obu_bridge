#!/usr/bin/env python
from __future__ import print_function

import math

import rospy
from gnss_comm.msg import GnssPVTSolnMsg


SECONDS_PER_GNSS_WEEK = 604800.0


class ManualReceiverPvtPublisher(object):
    """Publish an editable gnss_comm/GnssPVTSolnMsg without GNSS hardware."""

    def __init__(self):
        self.output_topic = rospy.get_param(
            "~output_topic", "/ublox_driver/receiver_pvt"
        )
        self.publish_rate_hz = float(
            rospy.get_param("~publish_rate_hz", 2.0)
        )
        self.advance_tow = bool(
            rospy.get_param("~advance_tow_with_ros_time", True)
        )
        if self.publish_rate_hz <= 0.0:
            raise ValueError("~publish_rate_hz must be greater than zero")

        self.started_at = rospy.Time.now()
        self.publisher = rospy.Publisher(
            self.output_topic, GnssPVTSolnMsg, queue_size=20
        )
        self.timer = rospy.Timer(
            rospy.Duration(1.0 / self.publish_rate_hz), self.on_timer
        )

    @staticmethod
    def _finite(name, value):
        result = float(value)
        if math.isnan(result) or math.isinf(result):
            raise ValueError("%s must be finite" % name)
        return result

    @staticmethod
    def _bounded_int(name, value, minimum, maximum):
        result = int(value)
        if result < minimum or result > maximum:
            raise ValueError(
                "%s must be in [%d, %d]" % (name, minimum, maximum)
            )
        return result

    def build_message(self, now):
        values = rospy.get_param("~message", {})
        if not isinstance(values, dict):
            raise ValueError("~message must be a YAML dictionary")

        message = GnssPVTSolnMsg()
        week = self._bounded_int(
            "message/time/week",
            values.get("time", {}).get("week", 0),
            0,
            4294967295,
        )
        tow = self._finite(
            "message/time/tow", values.get("time", {}).get("tow", 0.0)
        )
        if self.advance_tow:
            tow += max(0.0, (now - self.started_at).to_sec())
        if tow < 0.0:
            raise ValueError("message/time/tow must not be negative")
        week += int(tow // SECONDS_PER_GNSS_WEEK)
        tow %= SECONDS_PER_GNSS_WEEK
        if week > 4294967295:
            raise ValueError("message/time/week exceeds uint32 after TOW rollover")
        message.time.week = week
        message.time.tow = tow

        message.fix_type = self._bounded_int(
            "message/fix_type", values.get("fix_type", 3), 0, 5
        )
        message.valid_fix = bool(values.get("valid_fix", True))
        message.diff_soln = bool(values.get("diff_soln", False))
        message.carr_soln = self._bounded_int(
            "message/carr_soln", values.get("carr_soln", 0), 0, 2
        )
        message.num_sv = self._bounded_int(
            "message/num_sv", values.get("num_sv", 18), 0, 255
        )

        message.latitude = self._finite(
            "message/latitude", values.get("latitude", 31.2304)
        )
        message.longitude = self._finite(
            "message/longitude", values.get("longitude", 121.4737)
        )
        if message.latitude < -90.0 or message.latitude > 90.0:
            raise ValueError("message/latitude must be in [-90, 90]")
        if message.longitude < -180.0 or message.longitude > 180.0:
            raise ValueError("message/longitude must be in [-180, 180]")

        float_fields = (
            ("altitude", 4.0),
            ("height_msl", 0.0),
            ("h_acc", 0.5),
            ("v_acc", 1.0),
            ("p_dop", 1.2),
            ("vel_n", 0.0),
            ("vel_e", 5.0),
            ("vel_d", 0.0),
            ("vel_acc", 0.1),
        )
        for field, default in float_fields:
            setattr(
                message,
                field,
                self._finite("message/%s" % field, values.get(field, default)),
            )
        for field in ("h_acc", "v_acc", "p_dop", "vel_acc"):
            if getattr(message, field) < 0.0:
                raise ValueError("message/%s must not be negative" % field)
        return message

    def on_timer(self, event):
        try:
            message = self.build_message(event.current_real)
        except (KeyError, TypeError, ValueError) as exc:
            rospy.logerr_throttle(
                2.0, "Invalid manual receiver_pvt configuration: %s", exc
            )
            return

        self.publisher.publish(message)
        rospy.loginfo_throttle(
            5.0,
            "Manual receiver_pvt: week=%d tow=%.3f "
            "fix=%d LLA=(%.8f, %.8f, %.3f) "
            "NED velocity=(%.3f, %.3f, %.3f)",
            message.time.week,
            message.time.tow,
            message.fix_type,
            message.latitude,
            message.longitude,
            message.altitude,
            message.vel_n,
            message.vel_e,
            message.vel_d,
        )


if __name__ == "__main__":
    rospy.init_node("manual_receiver_pvt")
    try:
        node = ManualReceiverPvtPublisher()
    except ValueError as exc:
        rospy.logfatal(str(exc))
        raise SystemExit(1)
    rospy.loginfo(
        "Publishing editable gnss_comm/GnssPVTSolnMsg on %s at %.3f Hz",
        node.output_topic,
        node.publish_rate_hz,
    )
    rospy.spin()
