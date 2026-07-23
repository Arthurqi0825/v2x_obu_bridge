#!/usr/bin/env python
from __future__ import print_function

import rospy

from v2x_obu_bridge.msg import GnssObservation, V2XGnssRaw

try:
    from gnss_comm.msg import GnssMeasMsg
except ImportError:
    GnssMeasMsg = None


class GnssCommAdapter(object):
    """Map gnss_comm raw observations into a dependency-free wire message."""

    def __init__(self):
        if GnssMeasMsg is None:
            raise RuntimeError(
                "gnss_comm is required for /ublox_driver/range_meas"
            )
        self.input_topic = rospy.get_param(
            "~input_topic", "/ublox_driver/range_meas"
        )
        self.output_topic = rospy.get_param(
            "~output_topic", "/v2x/tx/gnss_raw"
        )
        self.publisher = rospy.Publisher(
            self.output_topic, V2XGnssRaw, queue_size=20
        )
        self.subscriber = rospy.Subscriber(
            self.input_topic, GnssMeasMsg, self.on_measurements, queue_size=50
        )

    def on_measurements(self, source):
        output = V2XGnssRaw()
        output.header.stamp = rospy.Time.now()
        output.header.frame_id = "gnss"
        if source.meas:
            output.gnss_week = source.meas[0].time.week
            output.tow_sec = source.meas[0].time.tow

        for item in source.meas:
            observation = GnssObservation()
            observation.satellite_id = item.sat
            observation.tow_sec = item.time.tow
            observation.frequencies_hz = item.freqs
            observation.cn0_db_hz = item.CN0
            observation.loss_lock_indicator = item.LLI
            observation.code = item.code
            observation.pseudorange_m = item.psr
            observation.pseudorange_std_m = item.psr_std
            observation.carrier_phase_cycles = item.cp
            observation.carrier_phase_std_cycles = item.cp_std
            observation.doppler_hz = item.dopp
            observation.doppler_std_hz = item.dopp_std
            observation.tracking_status = item.status
            output.observations.append(observation)
        self.publisher.publish(output)


if __name__ == "__main__":
    rospy.init_node("gnss_comm_adapter")
    try:
        adapter = GnssCommAdapter()
    except RuntimeError as exc:
        rospy.logfatal(str(exc))
        raise SystemExit(1)
    rospy.loginfo(
        "Forwarding %s -> %s",
        adapter.input_topic,
        adapter.output_topic,
    )
    rospy.spin()
