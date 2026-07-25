from __future__ import print_function

import os
import sys
import types
import unittest

try:
    from importlib import util as importlib_util
except ImportError:
    importlib_util = None
    import imp


def load_monitor_module():
    fake_rospy = types.ModuleType("rospy")
    fake_package = types.ModuleType("v2x_obu_bridge")
    fake_messages = types.ModuleType("v2x_obu_bridge.msg")
    fake_messages.V2XTimeSyncStatus = type(
        "V2XTimeSyncStatus", (object,), {}
    )

    names = ("rospy", "v2x_obu_bridge", "v2x_obu_bridge.msg")
    saved = dict((name, sys.modules.get(name)) for name in names)
    sys.modules["rospy"] = fake_rospy
    sys.modules["v2x_obu_bridge"] = fake_package
    sys.modules["v2x_obu_bridge.msg"] = fake_messages
    try:
        path = os.path.join(
            os.path.dirname(__file__), "..", "scripts", "time_sync_monitor.py"
        )
        if importlib_util is not None:
            spec = importlib_util.spec_from_file_location(
                "time_sync_monitor_under_test", path
            )
            module = importlib_util.module_from_spec(spec)
            spec.loader.exec_module(module)
            return module
        return imp.load_source("time_sync_monitor_under_test", path)
    finally:
        for name in names:
            if saved[name] is None:
                del sys.modules[name]
            else:
                sys.modules[name] = saved[name]


class TimeSyncMonitorParserTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.module = load_monitor_module()

    def test_parses_chronyc_tracking_csv(self):
        output = (
            "AABBCCDD,3,1784865918.0,0.000400,-0.000200,"
            "0.000300,1.2,-0.1,0.3,0.020,0.001,64.0,Normal\n"
        )
        result = self.module.parse_tracking_csv(output)
        self.assertEqual(result["reference_id"], "AABBCCDD")
        self.assertEqual(result["stratum"], 3)
        self.assertAlmostEqual(result["system_time_offset_sec"], 0.0004)
        self.assertAlmostEqual(result["root_delay_sec"], 0.02)
        self.assertEqual(result["leap_status"], "Normal")

    def test_rejects_incomplete_output(self):
        with self.assertRaises(ValueError):
            self.module.parse_tracking_csv("506 Cannot talk to daemon\n")


if __name__ == "__main__":
    unittest.main()
