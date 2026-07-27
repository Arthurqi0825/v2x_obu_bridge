#!/usr/bin/env python
from __future__ import print_function

import io
import hashlib
import os
import socket
import struct
import threading
import time
import uuid
import zlib
from collections import OrderedDict

import rospy
from std_msgs.msg import String

from v2x_obu_bridge.msg import (
    V2XFrame,
    V2XGnssRaw,
    V2XLatency,
    V2XPosition,
    V2XSerializedRos,
)


WIRE_MAGIC = b"V2XC"
WIRE_VERSION = 5
FLAG_FRAGMENTED = 0x01
TYPE_RAW = 0
TYPE_POSITION = 1
TYPE_GNSS_RAW = 2
TYPE_SERIALIZED_ROS = 3
# magic, version, type, flags, priority, sequence, message_id, send_ns,
# ttl_ms, fragment_index, fragment_count, total_len, crc32,
# sender_id_len, sender_uid_len, target_id_len, target_uid_len
WIRE_HEADER = struct.Struct("!4sBBBBIIQQIHHIIHHHH")


class ObuUdpBridge(object):
    def __init__(self):
        configured_uid = rospy.get_param("~device_uid", "").strip()
        self.device_uid = self._resolve_device_uid(configured_uid)
        configured_id = rospy.get_param("~device_id", "").strip()
        hostname = socket.gethostname().split(".")[0]
        self.device_id = configured_id or "%s-%s" % (
            hostname,
            self.device_uid[:8],
        )
        self.session_id = struct.unpack("!Q", os.urandom(8))[0]
        self.reject_identity_conflicts = bool(
            rospy.get_param("~reject_identity_conflicts", True)
        )
        self.identity_session_timeout = float(
            rospy.get_param("~identity_session_timeout_sec", 5.0)
        )
        self.duplicate_window = float(
            rospy.get_param("~duplicate_window_sec", 30.0)
        )
        self.duplicate_cache_size = int(
            rospy.get_param("~duplicate_cache_size", 4096)
        )
        self.obu_ip = rospy.get_param("~obu_ip", "192.168.1.101")
        self.obu_tx_port = int(rospy.get_param("~obu_tx_port", 7201))
        self.local_bind_ip = rospy.get_param("~local_bind_ip", "0.0.0.0")
        self.local_rx_port = int(rospy.get_param("~local_rx_port", 7202))
        self.socket_timeout = float(rospy.get_param("~socket_timeout", 0.5))
        self.max_datagram_bytes = int(
            rospy.get_param("~max_datagram_bytes", 1200)
        )
        self.max_message_bytes = int(
            rospy.get_param("~max_message_bytes", 1048576)
        )
        self.max_fragments = int(rospy.get_param("~max_fragments", 1024))
        self.reassembly_timeout = float(
            rospy.get_param("~reassembly_timeout_sec", 2.0)
        )
        self.raw_default_ttl_ms = int(
            rospy.get_param("~raw_default_ttl_ms", 1000)
        )

        if self.max_datagram_bytes <= WIRE_HEADER.size + 2:
            raise ValueError("max_datagram_bytes is too small")
        if self.max_datagram_bytes > 65507:
            raise ValueError("max_datagram_bytes exceeds UDP payload limit")

        self.topics = {
            "tx_raw": rospy.get_param("~tx_raw_topic", "/v2x/tx/raw"),
            "rx_raw": rospy.get_param("~rx_raw_topic", "/v2x/rx/raw"),
            "tx_position": rospy.get_param(
                "~tx_position_topic", "/v2x/tx/position"
            ),
            "rx_position": rospy.get_param(
                "~rx_position_topic", "/v2x/rx/position"
            ),
            "tx_gnss_raw": rospy.get_param(
                "~tx_gnss_raw_topic", "/v2x/tx/gnss_raw"
            ),
            "rx_gnss_raw": rospy.get_param(
                "~rx_gnss_raw_topic", "/v2x/rx/gnss_raw"
            ),
            "tx_serialized_ros": rospy.get_param(
                "~tx_serialized_ros_topic", "/v2x/tx/serialized_ros"
            ),
            "rx_serialized_ros": rospy.get_param(
                "~rx_serialized_ros_topic", "/v2x/rx/serialized_ros"
            ),
            "latency": rospy.get_param("~latency_topic", "/v2x/latency"),
            "identity_status": rospy.get_param(
                "~identity_status_topic", "/v2x/identity_status"
            ),
        }

        self.tx_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if rospy.get_param("~udp_broadcast", False):
            self.tx_socket.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)

        self.rx_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.rx_socket.bind((self.local_bind_ip, self.local_rx_port))
        self.rx_socket.settimeout(self.socket_timeout)

        # A random starting point avoids key reuse after a counter reset. The
        # random per-process session_id remains the primary restart boundary.
        self.sequence = struct.unpack("!I", os.urandom(4))[0]
        self.message_id = struct.unpack("!I", os.urandom(4))[0]
        self.counter_lock = threading.Lock()
        self.reassembly = {}
        self.seen_messages = OrderedDict()
        self.alias_to_uid = {self.device_id: self.device_uid}
        self.uid_to_alias = {self.device_uid: self.device_id}
        self.identity_conflicts = set()
        self.uid_sessions = {
            self.device_uid: (self.session_id, time.time())
        }

        self.publishers = {
            TYPE_RAW: rospy.Publisher(
                self.topics["rx_raw"], V2XFrame, queue_size=100
            ),
            TYPE_POSITION: rospy.Publisher(
                self.topics["rx_position"], V2XPosition, queue_size=100
            ),
            TYPE_GNSS_RAW: rospy.Publisher(
                self.topics["rx_gnss_raw"], V2XGnssRaw, queue_size=100
            ),
            TYPE_SERIALIZED_ROS: rospy.Publisher(
                self.topics["rx_serialized_ros"],
                V2XSerializedRos,
                queue_size=100,
            ),
        }
        self.message_classes = {
            TYPE_POSITION: V2XPosition,
            TYPE_GNSS_RAW: V2XGnssRaw,
            TYPE_SERIALIZED_ROS: V2XSerializedRos,
        }
        self.latency_pub = rospy.Publisher(
            self.topics["latency"], V2XLatency, queue_size=100
        )
        self.identity_status_pub = rospy.Publisher(
            self.topics["identity_status"], String, queue_size=20, latch=True
        )

        self.subscribers = [
            rospy.Subscriber(
                self.topics["tx_raw"], V2XFrame, self._send_raw, queue_size=100
            ),
            rospy.Subscriber(
                self.topics["tx_position"],
                V2XPosition,
                self._send_position,
                queue_size=100,
            ),
            rospy.Subscriber(
                self.topics["tx_gnss_raw"],
                V2XGnssRaw,
                self._send_gnss_raw,
                queue_size=100,
            ),
            rospy.Subscriber(
                self.topics["tx_serialized_ros"],
                V2XSerializedRos,
                self._send_serialized_ros,
                queue_size=100,
            ),
        ]

        self.thread = threading.Thread(target=self._receive_loop)
        self.thread.daemon = True
        self.thread.start()
        rospy.on_shutdown(self.close)

        rospy.loginfo(
            "V2X cluster bridge id=%s uid=%s session=%016x: "
            "UDP %s:%d -> %s:%d, protocol v%d, MTU=%d",
            self.device_id,
            self.device_uid,
            self.session_id,
            self.local_bind_ip,
            self.local_rx_port,
            self.obu_ip,
            self.obu_tx_port,
            WIRE_VERSION,
            self.max_datagram_bytes,
        )
        self.identity_status_pub.publish(
            String(
                data="READY id=%s uid=%s session=%016x"
                % (self.device_id, self.device_uid, self.session_id)
            )
        )

    def _next_ids(self):
        with self.counter_lock:
            sequence = self.sequence
            message_id = self.message_id
            self.sequence = (self.sequence + 1) & 0xFFFFFFFF
            self.message_id = (self.message_id + 1) & 0xFFFFFFFF
        return sequence, message_id

    def _send_raw(self, message):
        sequence, message_id = self._next_ids()
        sender_id = self.device_id
        payload = self._bytearray_to_bytes(bytearray(message.payload))
        self._send_payload(
            TYPE_RAW,
            1,
            sequence,
            message_id,
            sender_id,
            self.device_uid,
            self.session_id,
            "",
            "",
            self.raw_default_ttl_ms,
            payload,
        )

    def _send_position(self, message):
        sequence, message_id = self._next_ids()
        message.sequence = sequence
        message.sender_id = self.device_id
        message.device_uid = self.device_uid
        message.session_id = self.session_id
        message.send_time = rospy.Time.now()
        message.receive_time = rospy.Time()

        payload = self._serialize_ros(message)
        self._send_payload(
            TYPE_POSITION,
            1,
            sequence,
            message_id,
            message.sender_id,
            message.device_uid,
            message.session_id,
            "",
            "",
            1000,
            payload,
        )

    def _send_gnss_raw(self, message):
        sequence, message_id = self._next_ids()
        message.sequence = sequence
        message.sender_id = self.device_id
        message.device_uid = self.device_uid
        message.session_id = self.session_id
        message.send_time = rospy.Time.now()
        message.receive_time = rospy.Time()
        payload = self._serialize_ros(message)
        self._send_payload(
            TYPE_GNSS_RAW,
            1,
            sequence,
            message_id,
            message.sender_id,
            message.device_uid,
            message.session_id,
            "",
            "",
            1000,
            payload,
        )

    def _send_serialized_ros(self, message):
        sequence, message_id = self._next_ids()
        message.sequence = sequence
        message.sender_id = self.device_id
        message.device_uid = self.device_uid
        message.session_id = self.session_id
        message.send_time = rospy.Time.now()
        message.receive_time = rospy.Time()
        payload = self._serialize_ros(message)
        self._send_payload(
            TYPE_SERIALIZED_ROS,
            1,
            sequence,
            message_id,
            message.sender_id,
            message.device_uid,
            message.session_id,
            "",
            "",
            5000,
            payload,
        )

    def _send_payload(
        self,
        message_type,
        priority,
        sequence,
        message_id,
        sender_id,
        sender_uid,
        session_id,
        target_id,
        target_uid,
        ttl_ms,
        payload,
    ):
        if not payload:
            rospy.logwarn_throttle(5.0, "Ignoring empty V2X payload")
            return
        if len(payload) > self.max_message_bytes:
            rospy.logerr(
                "Dropping type=%d seq=%d: payload %d exceeds limit %d",
                message_type,
                sequence,
                len(payload),
                self.max_message_bytes,
            )
            return

        sender_bytes = sender_id.encode("utf-8")
        sender_uid_bytes = sender_uid.encode("ascii")
        target_bytes = target_id.encode("utf-8")
        target_uid_bytes = target_uid.encode("ascii")
        if any(
            len(value) > 65535
            for value in (
                sender_bytes,
                sender_uid_bytes,
                target_bytes,
                target_uid_bytes,
            )
        ):
            rospy.logerr("V2X identity field is too long")
            return

        fragment_capacity = (
            self.max_datagram_bytes
            - WIRE_HEADER.size
            - len(sender_bytes)
            - len(sender_uid_bytes)
            - len(target_bytes)
            - len(target_uid_bytes)
        )
        if fragment_capacity <= 0:
            rospy.logerr("Node IDs leave no space for payload")
            return
        fragment_count = (len(payload) + fragment_capacity - 1) // fragment_capacity
        if fragment_count > self.max_fragments:
            rospy.logerr(
                "Dropping type=%d seq=%d: %d fragments exceeds limit %d",
                message_type,
                sequence,
                fragment_count,
                self.max_fragments,
            )
            return

        send_ns = int(time.time() * 1000000000)
        checksum = zlib.crc32(payload) & 0xFFFFFFFF
        flags = FLAG_FRAGMENTED if fragment_count > 1 else 0

        try:
            for fragment_index in range(fragment_count):
                start = fragment_index * fragment_capacity
                chunk = payload[start:start + fragment_capacity]
                header = WIRE_HEADER.pack(
                    WIRE_MAGIC,
                    WIRE_VERSION,
                    message_type,
                    flags,
                    priority,
                    sequence,
                    message_id,
                    send_ns,
                    session_id,
                    ttl_ms,
                    fragment_index,
                    fragment_count,
                    len(payload),
                    checksum,
                    len(sender_bytes),
                    len(sender_uid_bytes),
                    len(target_bytes),
                    len(target_uid_bytes),
                )
                datagram = bytearray(header)
                datagram.extend(sender_bytes)
                datagram.extend(sender_uid_bytes)
                datagram.extend(target_bytes)
                datagram.extend(target_uid_bytes)
                datagram.extend(chunk)
                self.tx_socket.sendto(
                    datagram, (self.obu_ip, self.obu_tx_port)
                )
            rospy.loginfo(
                "TX type=%d sender=%s[%s] target=%s seq=%d bytes=%d fragments=%d",
                message_type,
                sender_id,
                sender_uid,
                target_id or "*",
                sequence,
                len(payload),
                fragment_count,
            )
        except OSError as exc:
            rospy.logerr_throttle(2.0, "V2X UDP send failed: %s", exc)

    def _receive_loop(self):
        while not rospy.is_shutdown():
            try:
                datagram, address = self.rx_socket.recvfrom(65535)
                receive_ns = int(time.time() * 1000000000)
            except socket.timeout:
                self._cleanup_reassembly()
                continue
            except OSError as exc:
                if not rospy.is_shutdown():
                    rospy.logerr("V2X UDP receive failed: %s", exc)
                break

            try:
                packet = self._parse_fragment(datagram)
                if packet is None:
                    continue
                payload = self._accept_fragment(packet)
                if payload is None:
                    continue
                if self._is_duplicate(packet):
                    rospy.logwarn_throttle(
                        5.0,
                        "Dropping duplicate V2X message sender=%s seq=%d",
                        packet["sender_id"],
                        packet["sequence"],
                    )
                    continue
                self._dispatch(packet, payload, address, receive_ns)
                self._remember_message(packet)
            except (ValueError, struct.error, UnicodeError) as exc:
                rospy.logwarn("Dropping invalid V2X packet: %s", exc)

    def _parse_fragment(self, datagram):
        if len(datagram) < WIRE_HEADER.size:
            raise ValueError("packet shorter than cluster header")
        fields = WIRE_HEADER.unpack(datagram[:WIRE_HEADER.size])
        if fields[0] != WIRE_MAGIC:
            raise ValueError("unknown wire magic")
        if fields[1] != WIRE_VERSION:
            raise ValueError("unsupported protocol version %d" % fields[1])

        sender_len = fields[14]
        sender_uid_len = fields[15]
        target_len = fields[16]
        target_uid_len = fields[17]
        payload_start = (
            WIRE_HEADER.size
            + sender_len
            + sender_uid_len
            + target_len
            + target_uid_len
        )
        if payload_start > len(datagram):
            raise ValueError("invalid node ID lengths")
        fragment_index = fields[10]
        fragment_count = fields[11]
        total_len = fields[12]
        if fragment_count == 0 or fragment_count > self.max_fragments:
            raise ValueError("invalid fragment count")
        if fragment_index >= fragment_count:
            raise ValueError("invalid fragment index")
        if total_len == 0 or total_len > self.max_message_bytes:
            raise ValueError("invalid total payload length")

        sender_start = WIRE_HEADER.size
        sender_uid_start = sender_start + sender_len
        target_start = sender_uid_start + sender_uid_len
        target_uid_start = target_start + target_len
        sender_id = datagram[sender_start:sender_uid_start].decode(
            "utf-8", errors="replace"
        )
        sender_uid = datagram[sender_uid_start:target_start].decode("ascii")
        target_id = datagram[target_start:target_uid_start].decode(
            "utf-8", errors="replace"
        )
        target_uid = datagram[target_uid_start:payload_start].decode("ascii")
        if not self._is_valid_uid(sender_uid):
            raise ValueError("invalid sender device_uid")
        if target_uid and not self._is_valid_uid(target_uid):
            raise ValueError("invalid target_uid")
        if target_uid:
            if target_uid != self.device_uid:
                return None
        elif target_id and target_id != "*" and target_id != self.device_id:
            return None

        session_id = fields[8]
        if not self._accept_identity(sender_id, sender_uid, session_id):
            return None

        return {
            "type": fields[2],
            "flags": fields[3],
            "priority": fields[4],
            "sequence": fields[5],
            "message_id": fields[6],
            "send_ns": fields[7],
            "session_id": session_id,
            "ttl_ms": fields[9],
            "fragment_index": fragment_index,
            "fragment_count": fragment_count,
            "total_len": total_len,
            "checksum": fields[13],
            "sender_id": sender_id,
            "sender_uid": sender_uid,
            "target_id": target_id,
            "target_uid": target_uid,
            "chunk": datagram[payload_start:],
        }

    def _accept_fragment(self, packet):
        if packet["fragment_count"] == 1:
            payload = packet["chunk"]
            self._validate_payload(packet, payload)
            return payload

        key = (
            packet["sender_uid"],
            packet["session_id"],
            packet["message_id"],
            packet["type"],
        )
        entry = self.reassembly.get(key)
        if entry is None:
            entry = {
                "created": time.time(),
                "count": packet["fragment_count"],
                "parts": {},
                "total_len": packet["total_len"],
                "checksum": packet["checksum"],
            }
            self.reassembly[key] = entry
        elif (
            entry["count"] != packet["fragment_count"]
            or entry["total_len"] != packet["total_len"]
            or entry["checksum"] != packet["checksum"]
        ):
            del self.reassembly[key]
            raise ValueError("fragment metadata changed during reassembly")

        entry["parts"][packet["fragment_index"]] = packet["chunk"]
        if len(entry["parts"]) != entry["count"]:
            return None

        payload = b"".join(entry["parts"][index] for index in range(entry["count"]))
        del self.reassembly[key]
        self._validate_payload(packet, payload)
        return payload

    def _validate_payload(self, packet, payload):
        if len(payload) != packet["total_len"]:
            raise ValueError("reassembled payload length mismatch")
        if (zlib.crc32(payload) & 0xFFFFFFFF) != packet["checksum"]:
            raise ValueError("payload CRC32 mismatch")

    def _dispatch(self, packet, payload, address, receive_ns):
        age_ns = receive_ns - packet["send_ns"]
        if packet["ttl_ms"] and age_ns > packet["ttl_ms"] * 1000000:
            rospy.logwarn(
                "Dropping expired type=%d sender=%s seq=%d age=%.3f ms ttl=%d ms",
                packet["type"],
                packet["sender_id"],
                packet["sequence"],
                age_ns / 1000000.0,
                packet["ttl_ms"],
            )
            return

        if packet["type"] == TYPE_RAW:
            message = V2XFrame()
            message.header.stamp = self._time_from_ns(receive_ns)
            message.header.frame_id = self.device_id
            message.sequence = packet["sequence"]
            message.device_id = packet["sender_id"]
            message.message_type = "raw"
            message.payload = list(bytearray(payload))
            message.source_ip = address[0]
            message.source_port = address[1]
        else:
            message_class = self.message_classes.get(packet["type"])
            if message_class is None:
                raise ValueError("unknown message type %d" % packet["type"])
            message = message_class()
            message.deserialize(payload)
            if (
                message.sender_id != packet["sender_id"]
                or message.device_uid != packet["sender_uid"]
                or message.session_id != packet["session_id"]
            ):
                raise ValueError("wire identity and ROS payload identity differ")
            message.send_time = self._time_from_ns(packet["send_ns"])
            message.receive_time = self._time_from_ns(receive_ns)

        self.publishers[packet["type"]].publish(message)
        self._publish_latency(packet, payload, address, receive_ns)
        rospy.loginfo(
            "RX type=%d sender=%s[%s] target=%s seq=%d bytes=%d latency=%.3f ms",
            packet["type"],
            packet["sender_id"],
            packet["sender_uid"],
            packet["target_id"] or "*",
            packet["sequence"],
            len(payload),
            age_ns / 1000000.0,
        )

    def _publish_latency(self, packet, payload, address, receive_ns):
        latency_ns = receive_ns - packet["send_ns"]
        timing = V2XLatency()
        timing.header.stamp = self._time_from_ns(receive_ns)
        timing.header.frame_id = self.device_id
        timing.sequence = packet["sequence"]
        timing.sender_id = packet["sender_id"]
        timing.sender_uid = packet["sender_uid"]
        timing.receiver_id = self.device_id
        timing.receiver_uid = self.device_uid
        timing.sender_session_id = packet["session_id"]
        timing.send_time = self._time_from_ns(packet["send_ns"])
        timing.receive_time = self._time_from_ns(receive_ns)
        timing.latency_ns = latency_ns
        timing.latency_ms = latency_ns / 1000000.0
        timing.payload = list(bytearray(payload))
        timing.source_ip = address[0]
        timing.source_port = address[1]
        self.latency_pub.publish(timing)

    def _cleanup_reassembly(self):
        now = time.time()
        expired = [
            key
            for key, entry in self.reassembly.items()
            if now - entry["created"] > self.reassembly_timeout
        ]
        for key in expired:
            del self.reassembly[key]
        if expired:
            rospy.logwarn("Discarded %d incomplete fragmented messages", len(expired))
        while self.seen_messages:
            _key, received_at = next(iter(self.seen_messages.items()))
            if (
                now - received_at <= self.duplicate_window
                and len(self.seen_messages) <= self.duplicate_cache_size
            ):
                break
            self.seen_messages.popitem(last=False)

    @staticmethod
    def _message_key(packet):
        return (
            packet["sender_uid"],
            packet["session_id"],
            packet["message_id"],
            packet["type"],
        )

    def _is_duplicate(self, packet):
        key = self._message_key(packet)
        received_at = self.seen_messages.get(key)
        return (
            received_at is not None
            and time.time() - received_at <= self.duplicate_window
        )

    def _remember_message(self, packet):
        key = self._message_key(packet)
        if key in self.seen_messages:
            del self.seen_messages[key]
        self.seen_messages[key] = time.time()
        self._cleanup_reassembly()

    def _accept_identity(self, sender_id, sender_uid, session_id):
        if sender_uid == self.device_uid:
            if session_id == self.session_id:
                return False
            self._identity_conflict(
                "UID %s is active in two sessions: local=%016x remote=%016x"
                % (sender_uid, self.session_id, session_id)
            )
            return not self.reject_identity_conflicts

        known_uid = self.alias_to_uid.get(sender_id)
        if known_uid is not None and known_uid != sender_uid:
            self._identity_conflict(
                "alias '%s' is used by both %s and %s"
                % (sender_id, known_uid, sender_uid)
            )
            return not self.reject_identity_conflicts

        known_alias = self.uid_to_alias.get(sender_uid)
        if known_alias is not None and known_alias != sender_id:
            self._identity_conflict(
                "UID %s advertises aliases '%s' and '%s'"
                % (sender_uid, known_alias, sender_id)
            )
            return not self.reject_identity_conflicts

        now = time.time()
        known_session = self.uid_sessions.get(sender_uid)
        if (
            known_session is not None
            and known_session[0] != session_id
            and now - known_session[1] < self.identity_session_timeout
        ):
            self._identity_conflict(
                "UID %s has simultaneous sessions %016x and %016x"
                % (sender_uid, known_session[0], session_id)
            )
            return not self.reject_identity_conflicts

        self.alias_to_uid[sender_id] = sender_uid
        self.uid_to_alias[sender_uid] = sender_id
        self.uid_sessions[sender_uid] = (session_id, now)
        return True

    def _identity_conflict(self, detail):
        if detail not in self.identity_conflicts:
            self.identity_conflicts.add(detail)
            text = "IDENTITY_CONFLICT " + detail
            rospy.logerr(text)
            self.identity_status_pub.publish(String(data=text))

    @classmethod
    def _resolve_device_uid(cls, configured_uid):
        if configured_uid:
            normalized = configured_uid.replace("-", "").lower()
            if not cls._is_valid_uid(normalized):
                raise ValueError(
                    "device_uid must contain exactly 32 hexadecimal characters"
                )
            return normalized

        machine_id = ""
        for path in ("/etc/machine-id", "/var/lib/dbus/machine-id"):
            try:
                with open(path, "r") as handle:
                    machine_id = handle.read().strip()
                if machine_id:
                    break
            except IOError:
                pass
        mac_value = "%012x" % uuid.getnode()
        seed = (machine_id + "|" + mac_value).encode("ascii")
        return hashlib.sha256(seed).hexdigest()[:32]

    @staticmethod
    def _is_valid_uid(value):
        return (
            len(value) == 32
            and all(character in "0123456789abcdef" for character in value)
        )

    @staticmethod
    def _serialize_ros(message):
        buffer_object = io.BytesIO()
        message.serialize(buffer_object)
        return buffer_object.getvalue()

    @staticmethod
    def _bytearray_to_bytes(value):
        # Works consistently on Python 2.7 and Python 3.
        return struct.pack("!%dB" % len(value), *value)

    @staticmethod
    def _time_from_ns(timestamp_ns):
        return rospy.Time(
            timestamp_ns // 1000000000,
            timestamp_ns % 1000000000,
        )

    def close(self):
        for udp_socket in (self.rx_socket, self.tx_socket):
            try:
                udp_socket.close()
            except OSError:
                pass


if __name__ == "__main__":
    rospy.init_node("obu_udp_bridge")
    try:
        ObuUdpBridge()
        rospy.spin()
    except (OSError, ValueError) as exc:
        rospy.logfatal("Cannot start V2X cluster bridge: %s", exc)
        raise SystemExit(1)
