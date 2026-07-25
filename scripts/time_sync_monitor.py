#!/usr/bin/env python
from __future__ import print_function

import io
import json
import math
import os
import re
import socket
import subprocess
import time

import rospy

from v2x_obu_bridge.msg import V2XTimeSyncStatus


TRACKING_FIELD_COUNT = 13


def parse_tracking_csv(output):
    """Parse `chronyc -c tracking` output from chrony 3.x/4.x."""
    try:
        text_type = unicode
    except NameError:
        text_type = str
    if not isinstance(output, text_type):
        output = output.decode("utf-8", "replace")
    values = None
    for line in output.splitlines():
        row = [item.strip() for item in line.split(",")]
        if len(row) >= TRACKING_FIELD_COUNT:
            values = row
    if values is None:
        raise ValueError("chronyc tracking returned no CSV record")

    return {
        "reference_id": values[0],
        "stratum": int(values[1]),
        "reference_time_unix_sec": float(values[2]),
        "system_time_offset_sec": float(values[3]),
        "last_offset_sec": float(values[4]),
        "rms_offset_sec": float(values[5]),
        "frequency_ppm": float(values[6]),
        "residual_frequency_ppm": float(values[7]),
        "skew_ppm": float(values[8]),
        "root_delay_sec": float(values[9]),
        "root_dispersion_sec": float(values[10]),
        "update_interval_sec": float(values[11]),
        "leap_status": values[12],
    }


class TimeSyncMonitor(object):
    """Publish chrony tracking data and optionally append it to JSONL."""

    def __init__(self):
        self.host = socket.gethostname()
        self.topic = rospy.get_param(
            "~topic", "/v2x/time_sync_status"
        )
        self.rate_hz = float(rospy.get_param("~rate", 1.0))
        self.max_abs_offset_sec = float(
            rospy.get_param("~max_abs_offset_sec", 0.01)
        )
        self.chronyc_command = rospy.get_param(
            "~chronyc_command", "chronyc"
        )
        self.log_dir = os.path.expandvars(
            os.path.expanduser(rospy.get_param("~log_dir", ""))
        )
        if self.rate_hz <= 0.0:
            raise ValueError("~rate must be greater than zero")
        if self.max_abs_offset_sec < 0.0:
            raise ValueError("~max_abs_offset_sec must not be negative")

        self.publisher = rospy.Publisher(
            self.topic, V2XTimeSyncStatus, queue_size=20
        )
        self.log_handle = None
        self.log_path = ""
        if self.log_dir:
            self._open_log()

    def _open_log(self):
        if not os.path.isdir(self.log_dir):
            os.makedirs(self.log_dir)
        safe_host = re.sub(r"[^A-Za-z0-9_.-]", "_", self.host)
        started = time.strftime("%Y%m%d_%H%M%S", time.localtime())
        self.log_path = os.path.join(
            self.log_dir, "time_sync_%s_%s.jsonl" % (safe_host, started)
        )
        self.log_handle = io.open(
            self.log_path, mode="a", encoding="utf-8"
        )
        rospy.loginfo("Writing time sync log to %s", self.log_path)

    def _sample(self):
        output = subprocess.check_output(
            [self.chronyc_command, "-c", "tracking"],
            stderr=subprocess.STDOUT,
        )
        return parse_tracking_csv(output)

    def _new_message(self):
        message = V2XTimeSyncStatus()
        message.header.stamp = rospy.Time.now()
        message.header.frame_id = self.host
        message.host = self.host
        return message

    def collect(self):
        message = self._new_message()
        try:
            data = self._sample()
            for field, value in data.items():
                setattr(message, field, value)
            message.available = True
            message.estimated_error_bound_sec = (
                abs(message.system_time_offset_sec)
                + message.root_dispersion_sec
                + 0.5 * message.root_delay_sec
            )
            leap = message.leap_status.strip().lower()
            message.synchronized = (
                leap not in ("not synchronised", "not synchronized")
                and message.stratum > 0
                and not math.isnan(message.system_time_offset_sec)
                and not math.isinf(message.system_time_offset_sec)
                and abs(message.system_time_offset_sec)
                <= self.max_abs_offset_sec
            )
        except (OSError, subprocess.CalledProcessError, ValueError) as exc:
            message.available = False
            message.synchronized = False
            message.error = str(exc)
            rospy.logwarn_throttle(
                5.0, "Cannot read chrony tracking status: %s", exc
            )
        return message

    def write_log(self, message):
        if self.log_handle is None:
            return
        record = {
            "ros_time_sec": message.header.stamp.to_sec(),
            "host": message.host,
            "available": message.available,
            "synchronized": message.synchronized,
            "reference_id": message.reference_id,
            "stratum": message.stratum,
            "reference_time_unix_sec": message.reference_time_unix_sec,
            "system_time_offset_sec": message.system_time_offset_sec,
            "last_offset_sec": message.last_offset_sec,
            "rms_offset_sec": message.rms_offset_sec,
            "frequency_ppm": message.frequency_ppm,
            "residual_frequency_ppm": message.residual_frequency_ppm,
            "skew_ppm": message.skew_ppm,
            "root_delay_sec": message.root_delay_sec,
            "root_dispersion_sec": message.root_dispersion_sec,
            "estimated_error_bound_sec": (
                message.estimated_error_bound_sec
            ),
            "update_interval_sec": message.update_interval_sec,
            "leap_status": message.leap_status,
            "error": message.error,
        }
        self.log_handle.write(
            json.dumps(record, sort_keys=True, ensure_ascii=False) + "\n"
        )
        self.log_handle.flush()

    def run(self):
        rate = rospy.Rate(self.rate_hz)
        while not rospy.is_shutdown():
            message = self.collect()
            self.publisher.publish(message)
            self.write_log(message)
            rospy.loginfo_throttle(
                10.0,
                "Time sync host=%s synchronized=%s offset=%.3f ms "
                "root_delay=%.3f ms error_bound=%.3f ms",
                message.host,
                message.synchronized,
                message.system_time_offset_sec * 1000.0,
                message.root_delay_sec * 1000.0,
                message.estimated_error_bound_sec * 1000.0,
            )
            rate.sleep()

    def close(self):
        if self.log_handle is not None:
            self.log_handle.close()
            self.log_handle = None


if __name__ == "__main__":
    rospy.init_node("v2x_time_sync_monitor")
    try:
        monitor = TimeSyncMonitor()
    except (OSError, ValueError) as exc:
        rospy.logfatal(str(exc))
        raise SystemExit(1)
    rospy.on_shutdown(monitor.close)
    monitor.run()
