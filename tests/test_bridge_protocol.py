from __future__ import print_function

import importlib.util
import os
import sys
import types
import unittest
from collections import OrderedDict


PACKAGE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BRIDGE_PATH = os.path.join(PACKAGE_DIR, "scripts", "obu_udp_bridge.py")


class FakeTime(object):
    def __init__(self, secs=0, nsecs=0):
        self.secs = secs
        self.nsecs = nsecs

    @classmethod
    def now(cls):
        return cls()

    def to_nsec(self):
        return self.secs * 1000000000 + self.nsecs


class DummyMessage(object):
    def __init__(self, **kwargs):
        self.__dict__.update(kwargs)


class DummyPublisher(object):
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class FakeSocket(object):
    def __init__(self):
        self.datagrams = []

    def sendto(self, payload, address):
        self.datagrams.append((bytes(payload), address))


def load_bridge_module():
    rospy = types.ModuleType("rospy")
    rospy.Time = FakeTime
    rospy.logerr = lambda *args, **kwargs: None
    rospy.logwarn = lambda *args, **kwargs: None
    rospy.logwarn_throttle = lambda *args, **kwargs: None
    rospy.loginfo = lambda *args, **kwargs: None
    rospy.is_shutdown = lambda: False
    sys.modules["rospy"] = rospy

    std_msgs = types.ModuleType("std_msgs")
    std_msgs_msg = types.ModuleType("std_msgs.msg")
    std_msgs_msg.String = DummyMessage
    std_msgs.msg = std_msgs_msg
    sys.modules["std_msgs"] = std_msgs
    sys.modules["std_msgs.msg"] = std_msgs_msg

    bridge_package = types.ModuleType("v2x_obu_bridge")
    bridge_messages = types.ModuleType("v2x_obu_bridge.msg")
    for name in (
        "V2XFrame",
        "V2XGnssRaw",
        "V2XLatency",
        "V2XPosition",
        "V2XSerializedRos",
    ):
        setattr(bridge_messages, name, DummyMessage)
    bridge_package.msg = bridge_messages
    sys.modules["v2x_obu_bridge"] = bridge_package
    sys.modules["v2x_obu_bridge.msg"] = bridge_messages

    spec = importlib.util.spec_from_file_location(
        "v2x_obu_bridge_script_under_test", BRIDGE_PATH
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


BRIDGE = load_bridge_module()


def make_sender():
    sender = BRIDGE.ObuUdpBridge.__new__(BRIDGE.ObuUdpBridge)
    sender.max_message_bytes = 1024 * 1024
    sender.max_datagram_bytes = 180
    sender.max_fragments = 1024
    sender.obu_ip = "127.0.0.1"
    sender.obu_tx_port = 7201
    sender.tx_socket = FakeSocket()
    return sender


def make_receiver():
    receiver = BRIDGE.ObuUdpBridge.__new__(BRIDGE.ObuUdpBridge)
    receiver.max_message_bytes = 1024 * 1024
    receiver.max_fragments = 1024
    receiver.device_id = "receiver"
    receiver.device_uid = "b" * 32
    receiver.session_id = 99
    receiver.reject_identity_conflicts = True
    receiver.identity_session_timeout = 5.0
    receiver.alias_to_uid = {receiver.device_id: receiver.device_uid}
    receiver.uid_to_alias = {receiver.device_uid: receiver.device_id}
    receiver.uid_sessions = {receiver.device_uid: (receiver.session_id, 0.0)}
    receiver.identity_conflicts = set()
    receiver.identity_status_pub = DummyPublisher()
    receiver.reassembly = {}
    receiver.reassembly_timeout = 2.0
    receiver.seen_messages = OrderedDict()
    receiver.duplicate_window = 30.0
    receiver.duplicate_cache_size = 4096
    return receiver


class BridgeProtocolTest(unittest.TestCase):
    def test_fragmentation_crc_reassembly_and_duplicate_window(self):
        sender = make_sender()
        payload = bytes(bytearray(index % 251 for index in range(900)))
        sender._send_payload(
            BRIDGE.TYPE_GNSS_RAW,
            1,
            123,
            456,
            "sender",
            "a" * 32,
            77,
            "",
            "",
            1000,
            payload,
        )
        self.assertGreater(len(sender.tx_socket.datagrams), 1)
        self.assertTrue(
            all(
                len(datagram) <= sender.max_datagram_bytes
                for datagram, _address in sender.tx_socket.datagrams
            )
        )

        receiver = make_receiver()
        completed = None
        last_packet = None
        for datagram, _address in reversed(sender.tx_socket.datagrams):
            last_packet = receiver._parse_fragment(datagram)
            candidate = receiver._accept_fragment(last_packet)
            if candidate is not None:
                completed = candidate

        self.assertEqual(payload, completed)
        self.assertFalse(receiver._is_duplicate(last_packet))
        receiver._remember_message(last_packet)
        self.assertTrue(receiver._is_duplicate(last_packet))

    def test_identity_alias_collision_is_rejected(self):
        receiver = make_receiver()
        self.assertTrue(receiver._accept_identity("car", "1" * 32, 1))
        self.assertFalse(receiver._accept_identity("car", "2" * 32, 2))
        self.assertEqual(1, len(receiver.identity_conflicts))

    def test_self_loop_is_suppressed(self):
        receiver = make_receiver()
        self.assertFalse(
            receiver._accept_identity(
                receiver.device_id, receiver.device_uid, receiver.session_id
            )
        )


if __name__ == "__main__":
    unittest.main()
