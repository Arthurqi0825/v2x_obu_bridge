from __future__ import print_function

import json
import os
import sys
import threading
import types
import unittest
from collections import OrderedDict

try:
    import importlib.util as importlib_util
except ImportError:
    importlib_util = None
    import imp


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


class DummyHeader(object):
    def __init__(self):
        self.stamp = None
        self.frame_id = ""


class DummyMessage(object):
    def __init__(self, **kwargs):
        self.header = DummyHeader()
        self.__dict__.update(kwargs)


class FakeWirePosition(object):
    def __init__(self):
        self.sender_id = ""
        self.device_uid = ""
        self.session_id = 0
        self.sequence = 0
        self.send_time = FakeTime()
        self.receive_time = FakeTime()

    def serialize(self, buffer_object):
        buffer_object.write(
            json.dumps(
                {
                    "sender_id": self.sender_id,
                    "device_uid": self.device_uid,
                    "session_id": self.session_id,
                    "sequence": self.sequence,
                },
                sort_keys=True,
            ).encode("utf-8")
        )

    def deserialize(self, payload):
        values = json.loads(payload.decode("utf-8"))
        self.sender_id = values["sender_id"]
        self.device_uid = values["device_uid"]
        self.session_id = values["session_id"]
        self.sequence = values["sequence"]


class DummyPublisher(object):
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class FakeSocket(object):
    def __init__(self):
        self.datagrams = []

    def sendto(self, payload, address):
        wire_bytes = BRIDGE.ObuUdpBridge._bytearray_to_bytes(bytearray(payload))
        self.datagrams.append((wire_bytes, address))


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

    module_name = "v2x_obu_bridge_script_under_test"
    if importlib_util is not None:
        spec = importlib_util.spec_from_file_location(module_name, BRIDGE_PATH)
        module = importlib_util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module
    return imp.load_source(module_name, BRIDGE_PATH)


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
        payload = BRIDGE.ObuUdpBridge._bytearray_to_bytes(
            bytearray(index % 251 for index in range(900))
        )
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

    def test_position_round_trip_adds_receive_timestamp_and_latency(self):
        sender = make_sender()
        sender.device_id = "sender"
        sender.device_uid = "a" * 32
        sender.session_id = 77
        sender.sequence = 123
        sender.message_id = 456
        sender.counter_lock = threading.Lock()

        position = FakeWirePosition()
        sender._send_position(position)
        self.assertGreater(len(sender.tx_socket.datagrams), 0)

        receiver = make_receiver()
        receiver.message_classes = {BRIDGE.TYPE_POSITION: FakeWirePosition}
        receiver.publishers = {BRIDGE.TYPE_POSITION: DummyPublisher()}
        receiver.latency_pub = DummyPublisher()
        final_packet = None
        completed = None
        for datagram, _address in sender.tx_socket.datagrams:
            final_packet = receiver._parse_fragment(datagram)
            completed = receiver._accept_fragment(final_packet)
        self.assertIsNotNone(completed)

        receive_ns = final_packet["send_ns"] + 5000000
        receiver._dispatch(
            final_packet, completed, ("127.0.0.1", 7201), receive_ns
        )
        received = receiver.publishers[BRIDGE.TYPE_POSITION].messages[0]
        self.assertEqual(final_packet["send_ns"], received.send_time.to_nsec())
        self.assertEqual(receive_ns, received.receive_time.to_nsec())
        latency = receiver.latency_pub.messages[0]
        self.assertEqual(5000000, latency.latency_ns)
        self.assertAlmostEqual(5.0, latency.latency_ms)


if __name__ == "__main__":
    unittest.main()
