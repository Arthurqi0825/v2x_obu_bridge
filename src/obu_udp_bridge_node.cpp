#include "v2x_obu_bridge/wire_protocol.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netpacket/packet.h>
#include <openssl/sha.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <ros/ros.h>
#include <ros/serialization.h>
#include <std_msgs/String.h>

#include <v2x_obu_bridge/V2XFrame.h>
#include <v2x_obu_bridge/V2XGnssRaw.h>
#include <v2x_obu_bridge/V2XLatency.h>
#include <v2x_obu_bridge/V2XPosition.h>
#include <v2x_obu_bridge/V2XSerializedRos.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cctype>
#include <cstdint>
#include <cstring>
#include <deque>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <mutex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

namespace v2x_obu_bridge {
namespace {

template <typename Value>
Value randomValue() {
  Value value = 0;
  std::ifstream stream("/dev/urandom", std::ios::in | std::ios::binary);
  if (!stream.read(reinterpret_cast<char*>(&value), sizeof(value))) {
    const std::uint64_t fallback =
        ros::WallTime::now().toNSec() ^
        static_cast<std::uint64_t>(::getpid());
    value = static_cast<Value>(fallback);
  }
  return value;
}

std::string trim(const std::string& value) {
  const std::string whitespace(" \t\r\n");
  const std::size_t first = value.find_first_not_of(whitespace);
  if (first == std::string::npos) {
    return std::string();
  }
  const std::size_t last = value.find_last_not_of(whitespace);
  return value.substr(first, last - first + 1U);
}

std::string readTextFile(const std::string& path) {
  std::ifstream stream(path.c_str());
  if (!stream) {
    return std::string();
  }
  std::ostringstream contents;
  contents << stream.rdbuf();
  return trim(contents.str());
}

std::string selectMacAddress() {
  struct ifaddrs* addresses = NULL;
  if (::getifaddrs(&addresses) != 0) {
    return std::string();
  }

  std::string local_address;
  std::string universal_address;
  for (struct ifaddrs* current = addresses;
       current != NULL;
       current = current->ifa_next) {
    if (current->ifa_addr == NULL ||
        current->ifa_addr->sa_family != AF_PACKET ||
        (current->ifa_flags & IFF_LOOPBACK) != 0) {
      continue;
    }
    const struct sockaddr_ll* link =
        reinterpret_cast<const struct sockaddr_ll*>(current->ifa_addr);
    if (link->sll_halen != 6U) {
      continue;
    }
    bool all_zero = true;
    for (unsigned int index = 0U; index < 6U; ++index) {
      all_zero = all_zero && link->sll_addr[index] == 0U;
    }
    if (all_zero || (link->sll_addr[0] & 0x01U) != 0U) {
      continue;
    }

    std::ostringstream text;
    text << std::hex << std::setfill('0');
    for (unsigned int index = 0U; index < 6U; ++index) {
      text << std::setw(2)
           << static_cast<unsigned int>(link->sll_addr[index]);
    }
    if ((link->sll_addr[0] & 0x02U) == 0U) {
      universal_address = text.str();
      break;
    }
    if (local_address.empty()) {
      local_address = text.str();
    }
  }
  ::freeifaddrs(addresses);
  return universal_address.empty() ? local_address : universal_address;
}

std::string sha256Hex(const std::string& value) {
  unsigned char digest[SHA256_DIGEST_LENGTH];
  ::SHA256(reinterpret_cast<const unsigned char*>(value.data()),
           value.size(),
           digest);
  std::ostringstream text;
  text << std::hex << std::setfill('0');
  for (std::size_t index = 0U; index < SHA256_DIGEST_LENGTH; ++index) {
    text << std::setw(2) << static_cast<unsigned int>(digest[index]);
  }
  return text.str();
}

std::string normalizedUid(const std::string& configured) {
  std::string uid;
  uid.reserve(configured.size());
  for (std::string::const_iterator it = configured.begin();
       it != configured.end();
       ++it) {
    if (*it != '-') {
      uid.push_back(static_cast<char>(
          std::tolower(static_cast<unsigned char>(*it))));
    }
  }
  return uid;
}

std::string resolveDeviceUid(const std::string& configured) {
  if (!configured.empty()) {
    const std::string uid = normalizedUid(configured);
    if (!wire::isValidUid(uid)) {
      throw std::runtime_error(
          "device_uid must contain exactly 32 hexadecimal characters");
    }
    return uid;
  }

  std::string machine_id = readTextFile("/etc/machine-id");
  if (machine_id.empty()) {
    machine_id = readTextFile("/var/lib/dbus/machine-id");
  }
  std::string mac = selectMacAddress();
  if (machine_id.empty() && mac.empty()) {
    char hostname[256] = {0};
    if (::gethostname(hostname, sizeof(hostname) - 1U) == 0) {
      machine_id = hostname;
    }
  }
  return sha256Hex(machine_id + "|" + mac).substr(0U, 32U);
}

std::string localHostname() {
  char hostname[256] = {0};
  if (::gethostname(hostname, sizeof(hostname) - 1U) != 0) {
    return "v2x";
  }
  std::string value(hostname);
  const std::size_t dot = value.find('.');
  return dot == std::string::npos ? value : value.substr(0U, dot);
}

ros::Time timeFromNs(std::uint64_t timestamp_ns) {
  ros::Time result;
  result.fromNSec(timestamp_ns);
  return result;
}

template <typename Message>
std::vector<std::uint8_t> serializeRos(const Message& message) {
  const std::uint32_t length =
      ros::serialization::serializationLength(message);
  std::vector<std::uint8_t> output(length);
  if (length != 0U) {
    ros::serialization::OStream stream(&output[0], length);
    ros::serialization::serialize(stream, message);
  }
  return output;
}

template <typename Message>
bool deserializeRos(const std::vector<std::uint8_t>& payload,
                    Message* message,
                    std::string* error) {
  try {
    std::uint8_t* bytes = payload.empty()
                              ? NULL
                              : const_cast<std::uint8_t*>(&payload[0]);
    ros::serialization::IStream stream(bytes, payload.size());
    ros::serialization::deserialize(stream, *message);
    return true;
  } catch (const std::exception& exception) {
    if (error != NULL) {
      *error = exception.what();
    }
    return false;
  }
}

std::int64_t signedDifference(std::uint64_t lhs, std::uint64_t rhs) {
  if (lhs >= rhs) {
    const std::uint64_t difference = lhs - rhs;
    return difference >
                   static_cast<std::uint64_t>(
                       std::numeric_limits<std::int64_t>::max())
               ? std::numeric_limits<std::int64_t>::max()
               : static_cast<std::int64_t>(difference);
  }
  const std::uint64_t difference = rhs - lhs;
  return difference >
                 static_cast<std::uint64_t>(
                     std::numeric_limits<std::int64_t>::max())
             ? std::numeric_limits<std::int64_t>::min()
             : -static_cast<std::int64_t>(difference);
}

struct MessageKey {
  std::string sender_uid;
  std::uint64_t session_id;
  std::uint32_t message_id;
  std::uint8_t type;

  bool operator<(const MessageKey& other) const {
    return std::tie(sender_uid, session_id, message_id, type) <
           std::tie(other.sender_uid,
                    other.session_id,
                    other.message_id,
                    other.type);
  }
};

MessageKey messageKey(const wire::Fragment& fragment) {
  MessageKey key;
  key.sender_uid = fragment.envelope.sender_uid;
  key.session_id = fragment.envelope.session_id;
  key.message_id = fragment.envelope.message_id;
  key.type = fragment.envelope.type;
  return key;
}

struct ReassemblyEntry {
  ros::WallTime created;
  std::uint16_t fragment_count;
  std::uint32_t total_length;
  std::uint32_t checksum;
  std::vector<std::vector<std::uint8_t> > parts;
  std::vector<bool> received;
  std::size_t received_count;
  std::size_t received_bytes;

  ReassemblyEntry()
      : fragment_count(0U),
        total_length(0U),
        checksum(0U),
        received_count(0U),
        received_bytes(0U) {}
};

struct SeenRecord {
  MessageKey key;
  ros::WallTime received_at;
};

}  // namespace

class ObuUdpBridgeCpp {
 public:
  ObuUdpBridgeCpp()
      : nh_(),
        private_nh_("~"),
        tx_socket_(-1),
        rx_socket_(-1),
        stopping_(false),
        sequence_(randomValue<std::uint32_t>()),
        message_id_(randomValue<std::uint32_t>()),
        session_id_(randomValue<std::uint64_t>()) {
    loadParameters();
    configureSockets();
    configureRos();
    receive_thread_ = std::thread(&ObuUdpBridgeCpp::receiveLoop, this);

    ROS_INFO_STREAM(
        "V2X C++ bridge id=" << device_id_ << " uid=" << device_uid_
        << " session=" << std::hex << std::setw(16) << std::setfill('0')
        << session_id_ << std::dec << ": UDP " << local_bind_ip_ << ":"
        << local_rx_port_ << " -> " << obu_ip_ << ":" << obu_tx_port_
        << ", protocol v" << static_cast<unsigned int>(wire::kVersion)
        << ", MTU=" << max_datagram_bytes_);
    publishIdentityStatus("READY implementation=cpp id=" + device_id_ +
                          " uid=" + device_uid_ + " session=" +
                          sessionText(session_id_));
  }

  ~ObuUdpBridgeCpp() {
    shutdown();
  }

  void shutdown() {
    bool expected = false;
    if (!stopping_.compare_exchange_strong(expected, true)) {
      return;
    }
    if (rx_socket_ >= 0) {
      ::shutdown(rx_socket_, SHUT_RDWR);
      ::close(rx_socket_);
      rx_socket_ = -1;
    }
    if (tx_socket_ >= 0) {
      ::close(tx_socket_);
      tx_socket_ = -1;
    }
    if (receive_thread_.joinable()) {
      receive_thread_.join();
    }
  }

 private:
  void loadParameters() {
    std::string configured_uid;
    private_nh_.param<std::string>("device_uid", configured_uid, "");
    device_uid_ = resolveDeviceUid(trim(configured_uid));

    private_nh_.param<std::string>("device_id", device_id_, "");
    device_id_ = trim(device_id_);
    if (device_id_.empty()) {
      device_id_ = localHostname() + "-" + device_uid_.substr(0U, 8U);
    }

    private_nh_.param("reject_identity_conflicts",
                      reject_identity_conflicts_,
                      true);
    private_nh_.param("identity_session_timeout_sec",
                      identity_session_timeout_sec_,
                      5.0);
    private_nh_.param("duplicate_window_sec", duplicate_window_sec_, 30.0);
    private_nh_.param("duplicate_cache_size", duplicate_cache_size_, 4096);
    private_nh_.param<std::string>("obu_ip", obu_ip_, "192.168.1.101");
    private_nh_.param("obu_tx_port", obu_tx_port_, 7201);
    private_nh_.param<std::string>("local_bind_ip",
                                   local_bind_ip_,
                                   "0.0.0.0");
    private_nh_.param("local_rx_port", local_rx_port_, 7202);
    private_nh_.param("socket_timeout", socket_timeout_sec_, 0.5);
    private_nh_.param("max_datagram_bytes", max_datagram_bytes_, 1200);
    private_nh_.param("max_message_bytes", max_message_bytes_, 1048576);
    private_nh_.param("max_fragments", max_fragments_, 1024);
    private_nh_.param("reassembly_timeout_sec",
                      reassembly_timeout_sec_,
                      2.0);
    private_nh_.param("raw_default_ttl_ms", raw_default_ttl_ms_, 1000);
    private_nh_.param("udp_broadcast", udp_broadcast_, false);

    private_nh_.param<std::string>(
        "tx_raw_topic", tx_raw_topic_, "/v2x/tx/raw");
    private_nh_.param<std::string>(
        "rx_raw_topic", rx_raw_topic_, "/v2x/rx/raw");
    private_nh_.param<std::string>(
        "tx_position_topic", tx_position_topic_, "/v2x/tx/position");
    private_nh_.param<std::string>(
        "rx_position_topic", rx_position_topic_, "/v2x/rx/position");
    private_nh_.param<std::string>(
        "tx_gnss_raw_topic", tx_gnss_raw_topic_, "/v2x/tx/gnss_raw");
    private_nh_.param<std::string>(
        "rx_gnss_raw_topic", rx_gnss_raw_topic_, "/v2x/rx/gnss_raw");
    private_nh_.param<std::string>("tx_serialized_ros_topic",
                                   tx_serialized_ros_topic_,
                                   "/v2x/tx/serialized_ros");
    private_nh_.param<std::string>("rx_serialized_ros_topic",
                                   rx_serialized_ros_topic_,
                                   "/v2x/rx/serialized_ros");
    private_nh_.param<std::string>(
        "latency_topic", latency_topic_, "/v2x/latency");
    private_nh_.param<std::string>("identity_status_topic",
                                   identity_status_topic_,
                                   "/v2x/identity_status");

    if (max_datagram_bytes_ <=
            static_cast<int>(wire::kHeaderSize + 2U) ||
        max_datagram_bytes_ > 65507) {
      throw std::runtime_error(
          "max_datagram_bytes must be between 59 and 65507");
    }
    if (max_message_bytes_ <= 0 || max_fragments_ <= 0 ||
        duplicate_cache_size_ <= 0) {
      throw std::runtime_error("message, fragment and cache limits must be > 0");
    }
    if (obu_tx_port_ <= 0 || obu_tx_port_ > 65535 ||
        local_rx_port_ <= 0 || local_rx_port_ > 65535) {
      throw std::runtime_error("UDP ports must be between 1 and 65535");
    }

    alias_to_uid_[device_id_] = device_uid_;
    uid_to_alias_[device_uid_] = device_id_;
    uid_sessions_[device_uid_] =
        std::make_pair(session_id_, ros::WallTime::now());
  }

  void configureSockets() {
    tx_socket_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (tx_socket_ < 0) {
      throwSocketError("cannot create transmit socket");
    }
    if (udp_broadcast_) {
      const int enabled = 1;
      if (::setsockopt(tx_socket_,
                       SOL_SOCKET,
                       SO_BROADCAST,
                       &enabled,
                       sizeof(enabled)) != 0) {
        throwSocketError("cannot enable UDP broadcast");
      }
    }
    resolveTransmitAddress();

    rx_socket_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (rx_socket_ < 0) {
      throwSocketError("cannot create receive socket");
    }
    const int reuse = 1;
    if (::setsockopt(rx_socket_,
                     SOL_SOCKET,
                     SO_REUSEADDR,
                     &reuse,
                     sizeof(reuse)) != 0) {
      throwSocketError("cannot enable SO_REUSEADDR");
    }
    struct timeval timeout;
    timeout.tv_sec = static_cast<long>(socket_timeout_sec_);
    timeout.tv_usec = static_cast<long>(
        (socket_timeout_sec_ - static_cast<double>(timeout.tv_sec)) * 1e6);
    if (::setsockopt(rx_socket_,
                     SOL_SOCKET,
                     SO_RCVTIMEO,
                     &timeout,
                     sizeof(timeout)) != 0) {
      throwSocketError("cannot set receive timeout");
    }

    struct sockaddr_in local;
    std::memset(&local, 0, sizeof(local));
    local.sin_family = AF_INET;
    local.sin_port = htons(static_cast<std::uint16_t>(local_rx_port_));
    if (local_bind_ip_ == "0.0.0.0" || local_bind_ip_.empty()) {
      local.sin_addr.s_addr = htonl(INADDR_ANY);
    } else if (::inet_pton(
                   AF_INET, local_bind_ip_.c_str(), &local.sin_addr) != 1) {
      throw std::runtime_error("local_bind_ip must be an IPv4 address");
    }
    if (::bind(rx_socket_,
               reinterpret_cast<struct sockaddr*>(&local),
               sizeof(local)) != 0) {
      throwSocketError("cannot bind receive socket");
    }
  }

  void resolveTransmitAddress() {
    std::memset(&transmit_address_, 0, sizeof(transmit_address_));
    struct addrinfo hints;
    std::memset(&hints, 0, sizeof(hints));
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_DGRAM;
    std::ostringstream port;
    port << obu_tx_port_;
    struct addrinfo* result = NULL;
    const int status =
        ::getaddrinfo(obu_ip_.c_str(), port.str().c_str(), &hints, &result);
    if (status != 0 || result == NULL) {
      throw std::runtime_error(
          std::string("cannot resolve obu_ip: ") + ::gai_strerror(status));
    }
    std::memcpy(&transmit_address_, result->ai_addr, sizeof(transmit_address_));
    ::freeaddrinfo(result);
  }

  void configureRos() {
    raw_pub_ = nh_.advertise<V2XFrame>(rx_raw_topic_, 100);
    position_pub_ = nh_.advertise<V2XPosition>(rx_position_topic_, 100);
    gnss_raw_pub_ = nh_.advertise<V2XGnssRaw>(rx_gnss_raw_topic_, 100);
    serialized_ros_pub_ =
        nh_.advertise<V2XSerializedRos>(rx_serialized_ros_topic_, 100);
    latency_pub_ = nh_.advertise<V2XLatency>(latency_topic_, 100);
    identity_status_pub_ =
        nh_.advertise<std_msgs::String>(identity_status_topic_, 20, true);

    raw_sub_ =
        nh_.subscribe(tx_raw_topic_, 100, &ObuUdpBridgeCpp::onRaw, this);
    position_sub_ = nh_.subscribe(
        tx_position_topic_, 100, &ObuUdpBridgeCpp::onPosition, this);
    gnss_raw_sub_ = nh_.subscribe(
        tx_gnss_raw_topic_, 100, &ObuUdpBridgeCpp::onGnssRaw, this);
    serialized_ros_sub_ =
        nh_.subscribe(tx_serialized_ros_topic_,
                      100,
                      &ObuUdpBridgeCpp::onSerializedRos,
                      this);
  }

  void onRaw(const V2XFrame::ConstPtr& input) {
    const std::pair<std::uint32_t, std::uint32_t> ids = nextIds();
    sendPayload(wire::kRaw,
                1U,
                ids.first,
                ids.second,
                static_cast<std::uint32_t>(raw_default_ttl_ms_),
                input->payload);
  }

  void onPosition(const V2XPosition::ConstPtr& input) {
    V2XPosition output = *input;
    const std::pair<std::uint32_t, std::uint32_t> ids = nextIds();
    prepareMessage(ids.first, &output);
    sendPayload(wire::kPosition,
                1U,
                ids.first,
                ids.second,
                1000U,
                serializeRos(output),
                output.send_time.toNSec());
  }

  void onGnssRaw(const V2XGnssRaw::ConstPtr& input) {
    V2XGnssRaw output = *input;
    const std::pair<std::uint32_t, std::uint32_t> ids = nextIds();
    prepareMessage(ids.first, &output);
    sendPayload(wire::kGnssRaw,
                1U,
                ids.first,
                ids.second,
                1000U,
                serializeRos(output),
                output.send_time.toNSec());
  }

  void onSerializedRos(const V2XSerializedRos::ConstPtr& input) {
    V2XSerializedRos output = *input;
    const std::pair<std::uint32_t, std::uint32_t> ids = nextIds();
    prepareMessage(ids.first, &output);
    sendPayload(wire::kSerializedRos,
                1U,
                ids.first,
                ids.second,
                5000U,
                serializeRos(output),
                output.send_time.toNSec());
  }

  template <typename Message>
  void prepareMessage(std::uint32_t sequence, Message* message) {
    message->sequence = sequence;
    message->sender_id = device_id_;
    message->device_uid = device_uid_;
    message->session_id = session_id_;
    message->send_time = ros::Time::now();
    message->receive_time = ros::Time();
  }

  std::pair<std::uint32_t, std::uint32_t> nextIds() {
    std::lock_guard<std::mutex> lock(counter_mutex_);
    const std::pair<std::uint32_t, std::uint32_t> result(sequence_, message_id_);
    ++sequence_;
    ++message_id_;
    return result;
  }

  void sendPayload(std::uint8_t type,
                   std::uint8_t priority,
                   std::uint32_t sequence,
                   std::uint32_t message_id,
                   std::uint32_t ttl_ms,
                   const std::vector<std::uint8_t>& payload,
                   std::uint64_t send_time_ns = 0U) {
    if (payload.empty()) {
      ROS_WARN_STREAM_THROTTLE(5.0, "Ignoring empty V2X payload");
      return;
    }
    if (payload.size() > static_cast<std::size_t>(max_message_bytes_)) {
      ROS_ERROR_STREAM("Dropping type=" << static_cast<unsigned int>(type)
                       << " seq=" << sequence << ": payload "
                       << payload.size() << " exceeds "
                       << max_message_bytes_);
      return;
    }

    wire::Envelope envelope;
    envelope.type = type;
    envelope.priority = priority;
    envelope.sequence = sequence;
    envelope.message_id = message_id;
    envelope.send_time_ns =
        send_time_ns == 0U ? ros::Time::now().toNSec() : send_time_ns;
    envelope.session_id = session_id_;
    envelope.ttl_ms = ttl_ms;
    envelope.sender_id = device_id_;
    envelope.sender_uid = device_uid_;

    std::vector<std::vector<std::uint8_t> > datagrams;
    std::string error;
    if (!wire::encodeFragments(envelope,
                               payload,
                               static_cast<std::size_t>(max_datagram_bytes_),
                               static_cast<std::size_t>(max_fragments_),
                               &datagrams,
                               &error)) {
      ROS_ERROR_STREAM("Cannot encode V2X message: " << error);
      return;
    }

    for (std::vector<std::vector<std::uint8_t> >::const_iterator it =
             datagrams.begin();
         it != datagrams.end();
         ++it) {
      const ssize_t sent = ::sendto(
          tx_socket_,
          &(*it)[0],
          it->size(),
          0,
          reinterpret_cast<const struct sockaddr*>(&transmit_address_),
          sizeof(transmit_address_));
      if (sent < 0 || static_cast<std::size_t>(sent) != it->size()) {
        ROS_ERROR_STREAM_THROTTLE(
            2.0, "V2X UDP send failed: " << std::strerror(errno));
        return;
      }
    }
    ROS_INFO_STREAM("TX implementation=cpp type="
                    << static_cast<unsigned int>(type)
                    << " sender=" << device_id_ << "[" << device_uid_
                    << "] target=* seq=" << sequence
                    << " bytes=" << payload.size()
                    << " fragments=" << datagrams.size());
  }

  void receiveLoop() {
    std::vector<std::uint8_t> buffer(65535U);
    while (!stopping_ && ros::ok()) {
      struct sockaddr_in source;
      socklen_t source_length = sizeof(source);
      const ssize_t received = ::recvfrom(
          rx_socket_,
          &buffer[0],
          buffer.size(),
          0,
          reinterpret_cast<struct sockaddr*>(&source),
          &source_length);
      if (received < 0) {
        if (stopping_) {
          break;
        }
        if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
          cleanupCaches();
          continue;
        }
        ROS_ERROR_STREAM("V2X UDP receive failed: " << std::strerror(errno));
        break;
      }
      const std::uint64_t receive_ns = ros::Time::now().toNSec();
      std::vector<std::uint8_t> datagram(
          buffer.begin(), buffer.begin() + received);
      handleDatagram(datagram, source, receive_ns);
    }
  }

  void handleDatagram(const std::vector<std::uint8_t>& datagram,
                      const struct sockaddr_in& source,
                      std::uint64_t receive_ns) {
    wire::Fragment fragment;
    std::string error;
    if (!wire::parseFragment(datagram,
                             static_cast<std::size_t>(max_message_bytes_),
                             static_cast<std::size_t>(max_fragments_),
                             &fragment,
                             &error)) {
      ROS_WARN_STREAM("Dropping invalid V2X packet: " << error);
      return;
    }
    if (!fragment.envelope.target_uid.empty()) {
      if (fragment.envelope.target_uid != device_uid_) {
        return;
      }
    } else if (!fragment.envelope.target_id.empty() &&
               fragment.envelope.target_id != "*" &&
               fragment.envelope.target_id != device_id_) {
      return;
    }
    if (!acceptIdentity(fragment.envelope.sender_id,
                        fragment.envelope.sender_uid,
                        fragment.envelope.session_id)) {
      return;
    }

    std::vector<std::uint8_t> payload;
    if (!acceptFragment(fragment, &payload, &error)) {
      if (!error.empty()) {
        ROS_WARN_STREAM("Dropping invalid V2X fragment: " << error);
      }
      return;
    }
    if (isDuplicate(fragment)) {
      ROS_WARN_STREAM_THROTTLE(
          5.0,
          "Dropping duplicate V2X message sender="
              << fragment.envelope.sender_id
              << " seq=" << fragment.envelope.sequence);
      return;
    }
    if (dispatch(fragment, payload, source, receive_ns, &error)) {
      rememberMessage(fragment);
    } else {
      ROS_WARN_STREAM("Dropping invalid V2X payload: " << error);
    }
  }

  bool acceptFragment(const wire::Fragment& fragment,
                      std::vector<std::uint8_t>* payload,
                      std::string* error) {
    if (fragment.fragment_count == 1U) {
      if (!wire::validatePayload(fragment, fragment.payload, error)) {
        return false;
      }
      *payload = fragment.payload;
      return true;
    }

    const MessageKey key = messageKey(fragment);
    ReassemblyEntry& entry = reassembly_[key];
    if (entry.fragment_count == 0U) {
      entry.created = ros::WallTime::now();
      entry.fragment_count = fragment.fragment_count;
      entry.total_length = fragment.total_length;
      entry.checksum = fragment.checksum;
      entry.parts.resize(fragment.fragment_count);
      entry.received.assign(fragment.fragment_count, false);
    } else if (entry.fragment_count != fragment.fragment_count ||
               entry.total_length != fragment.total_length ||
               entry.checksum != fragment.checksum) {
      reassembly_.erase(key);
      *error = "fragment metadata changed during reassembly";
      return false;
    }

    if (!entry.received[fragment.fragment_index]) {
      if (entry.received_bytes + fragment.payload.size() >
          entry.total_length) {
        reassembly_.erase(key);
        *error = "fragments exceed declared total payload length";
        return false;
      }
      entry.parts[fragment.fragment_index] = fragment.payload;
      entry.received[fragment.fragment_index] = true;
      ++entry.received_count;
      entry.received_bytes += fragment.payload.size();
    }
    if (entry.received_count != entry.fragment_count) {
      error->clear();
      return false;
    }

    payload->clear();
    payload->reserve(entry.total_length);
    for (std::size_t index = 0U; index < entry.parts.size(); ++index) {
      payload->insert(payload->end(),
                      entry.parts[index].begin(),
                      entry.parts[index].end());
    }
    reassembly_.erase(key);
    return wire::validatePayload(fragment, *payload, error);
  }

  bool dispatch(const wire::Fragment& fragment,
                const std::vector<std::uint8_t>& payload,
                const struct sockaddr_in& source,
                std::uint64_t receive_ns,
                std::string* error) {
    const std::int64_t age_ns =
        signedDifference(receive_ns, fragment.envelope.send_time_ns);
    if (fragment.envelope.ttl_ms != 0U &&
        age_ns > static_cast<std::int64_t>(fragment.envelope.ttl_ms) *
                     1000000LL) {
      std::ostringstream text;
      text << "expired message age=" << (age_ns / 1000000.0)
           << " ms ttl=" << fragment.envelope.ttl_ms << " ms";
      *error = text.str();
      return false;
    }

    switch (fragment.envelope.type) {
      case wire::kRaw: {
        V2XFrame message;
        message.header.stamp = timeFromNs(receive_ns);
        message.header.frame_id = device_id_;
        message.sequence = fragment.envelope.sequence;
        message.device_id = fragment.envelope.sender_id;
        message.message_type = "raw";
        message.payload = payload;
        message.source_ip = sourceAddress(source);
        message.source_port = ntohs(source.sin_port);
        raw_pub_.publish(message);
        break;
      }
      case wire::kPosition: {
        V2XPosition message;
        if (!deserializeRos(payload, &message, error) ||
            !validateInnerIdentity(fragment, message, error)) {
          return false;
        }
        message.send_time = timeFromNs(fragment.envelope.send_time_ns);
        message.receive_time = timeFromNs(receive_ns);
        position_pub_.publish(message);
        break;
      }
      case wire::kGnssRaw: {
        V2XGnssRaw message;
        if (!deserializeRos(payload, &message, error) ||
            !validateInnerIdentity(fragment, message, error)) {
          return false;
        }
        message.send_time = timeFromNs(fragment.envelope.send_time_ns);
        message.receive_time = timeFromNs(receive_ns);
        gnss_raw_pub_.publish(message);
        break;
      }
      case wire::kSerializedRos: {
        V2XSerializedRos message;
        if (!deserializeRos(payload, &message, error) ||
            !validateInnerIdentity(fragment, message, error)) {
          return false;
        }
        message.send_time = timeFromNs(fragment.envelope.send_time_ns);
        message.receive_time = timeFromNs(receive_ns);
        serialized_ros_pub_.publish(message);
        break;
      }
      default:
        *error = "unknown message type";
        return false;
    }

    publishLatency(fragment, payload, source, receive_ns, age_ns);
    ROS_INFO_STREAM("RX implementation=cpp type="
                    << static_cast<unsigned int>(fragment.envelope.type)
                    << " sender=" << fragment.envelope.sender_id << "["
                    << fragment.envelope.sender_uid << "] target="
                    << (fragment.envelope.target_id.empty()
                            ? "*"
                            : fragment.envelope.target_id)
                    << " seq=" << fragment.envelope.sequence
                    << " bytes=" << payload.size()
                    << " latency=" << (age_ns / 1000000.0) << " ms");
    return true;
  }

  template <typename Message>
  bool validateInnerIdentity(const wire::Fragment& fragment,
                             const Message& message,
                             std::string* error) const {
    if (message.sender_id != fragment.envelope.sender_id ||
        message.device_uid != fragment.envelope.sender_uid ||
        message.session_id != fragment.envelope.session_id) {
      *error = "wire identity and ROS payload identity differ";
      return false;
    }
    return true;
  }

  void publishLatency(const wire::Fragment& fragment,
                      const std::vector<std::uint8_t>& payload,
                      const struct sockaddr_in& source,
                      std::uint64_t receive_ns,
                      std::int64_t latency_ns) {
    V2XLatency timing;
    timing.header.stamp = timeFromNs(receive_ns);
    timing.header.frame_id = device_id_;
    timing.sequence = fragment.envelope.sequence;
    timing.sender_id = fragment.envelope.sender_id;
    timing.sender_uid = fragment.envelope.sender_uid;
    timing.receiver_id = device_id_;
    timing.receiver_uid = device_uid_;
    timing.sender_session_id = fragment.envelope.session_id;
    timing.send_time = timeFromNs(fragment.envelope.send_time_ns);
    timing.receive_time = timeFromNs(receive_ns);
    timing.latency_ns = latency_ns;
    timing.latency_ms = latency_ns / 1000000.0;
    timing.payload = payload;
    timing.source_ip = sourceAddress(source);
    timing.source_port = ntohs(source.sin_port);
    latency_pub_.publish(timing);
  }

  bool acceptIdentity(const std::string& sender_id,
                      const std::string& sender_uid,
                      std::uint64_t session_id) {
    if (sender_uid == device_uid_) {
      if (session_id == session_id_) {
        return false;
      }
      identityConflict("UID " + sender_uid +
                       " is active in two sessions: local=" +
                       sessionText(session_id_) + " remote=" +
                       sessionText(session_id));
      return !reject_identity_conflicts_;
    }

    const std::map<std::string, std::string>::const_iterator known_uid =
        alias_to_uid_.find(sender_id);
    if (known_uid != alias_to_uid_.end() &&
        known_uid->second != sender_uid) {
      identityConflict("alias '" + sender_id + "' is used by both " +
                       known_uid->second + " and " + sender_uid);
      return !reject_identity_conflicts_;
    }

    const std::map<std::string, std::string>::const_iterator known_alias =
        uid_to_alias_.find(sender_uid);
    if (known_alias != uid_to_alias_.end() &&
        known_alias->second != sender_id) {
      identityConflict("UID " + sender_uid + " advertises aliases '" +
                       known_alias->second + "' and '" + sender_id + "'");
      return !reject_identity_conflicts_;
    }

    const ros::WallTime now = ros::WallTime::now();
    const std::map<std::string,
                   std::pair<std::uint64_t, ros::WallTime> >::const_iterator
        known_session = uid_sessions_.find(sender_uid);
    if (known_session != uid_sessions_.end() &&
        known_session->second.first != session_id &&
        (now - known_session->second.second).toSec() <
            identity_session_timeout_sec_) {
      identityConflict("UID " + sender_uid +
                       " has simultaneous sessions " +
                       sessionText(known_session->second.first) + " and " +
                       sessionText(session_id));
      return !reject_identity_conflicts_;
    }

    alias_to_uid_[sender_id] = sender_uid;
    uid_to_alias_[sender_uid] = sender_id;
    uid_sessions_[sender_uid] = std::make_pair(session_id, now);
    return true;
  }

  void identityConflict(const std::string& detail) {
    if (identity_conflicts_.insert(detail).second) {
      const std::string text = "IDENTITY_CONFLICT " + detail;
      ROS_ERROR_STREAM(text);
      publishIdentityStatus(text);
    }
  }

  bool isDuplicate(const wire::Fragment& fragment) const {
    const std::map<MessageKey, ros::WallTime>::const_iterator found =
        seen_messages_.find(messageKey(fragment));
    return found != seen_messages_.end() &&
           (ros::WallTime::now() - found->second).toSec() <=
               duplicate_window_sec_;
  }

  void rememberMessage(const wire::Fragment& fragment) {
    const MessageKey key = messageKey(fragment);
    const ros::WallTime now = ros::WallTime::now();
    seen_messages_[key] = now;
    SeenRecord record;
    record.key = key;
    record.received_at = now;
    seen_order_.push_back(record);
    cleanupCaches();
  }

  void cleanupCaches() {
    const ros::WallTime now = ros::WallTime::now();
    for (std::map<MessageKey, ReassemblyEntry>::iterator it =
             reassembly_.begin();
         it != reassembly_.end();) {
      if ((now - it->second.created).toSec() > reassembly_timeout_sec_) {
        it = reassembly_.erase(it);
      } else {
        ++it;
      }
    }

    while (!seen_order_.empty()) {
      const SeenRecord& oldest = seen_order_.front();
      const bool expired =
          (now - oldest.received_at).toSec() > duplicate_window_sec_;
      const bool oversized =
          seen_messages_.size() >
          static_cast<std::size_t>(duplicate_cache_size_);
      if (!expired && !oversized) {
        break;
      }
      const std::map<MessageKey, ros::WallTime>::iterator current =
          seen_messages_.find(oldest.key);
      if (current != seen_messages_.end() &&
          current->second.toNSec() == oldest.received_at.toNSec()) {
        seen_messages_.erase(current);
      }
      seen_order_.pop_front();
    }
  }

  void publishIdentityStatus(const std::string& text) {
    std_msgs::String status;
    status.data = text;
    identity_status_pub_.publish(status);
  }

  static std::string sourceAddress(const struct sockaddr_in& address) {
    char buffer[INET_ADDRSTRLEN] = {0};
    if (::inet_ntop(AF_INET,
                    &address.sin_addr,
                    buffer,
                    sizeof(buffer)) == NULL) {
      return std::string();
    }
    return buffer;
  }

  static std::string sessionText(std::uint64_t session) {
    std::ostringstream text;
    text << std::hex << std::setw(16) << std::setfill('0') << session;
    return text.str();
  }

  static void throwSocketError(const std::string& context) {
    throw std::runtime_error(context + ": " + std::strerror(errno));
  }

  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;

  std::string device_id_;
  std::string device_uid_;
  bool reject_identity_conflicts_;
  double identity_session_timeout_sec_;
  double duplicate_window_sec_;
  int duplicate_cache_size_;
  std::string obu_ip_;
  int obu_tx_port_;
  std::string local_bind_ip_;
  int local_rx_port_;
  double socket_timeout_sec_;
  int max_datagram_bytes_;
  int max_message_bytes_;
  int max_fragments_;
  double reassembly_timeout_sec_;
  int raw_default_ttl_ms_;
  bool udp_broadcast_;

  std::string tx_raw_topic_;
  std::string rx_raw_topic_;
  std::string tx_position_topic_;
  std::string rx_position_topic_;
  std::string tx_gnss_raw_topic_;
  std::string rx_gnss_raw_topic_;
  std::string tx_serialized_ros_topic_;
  std::string rx_serialized_ros_topic_;
  std::string latency_topic_;
  std::string identity_status_topic_;

  int tx_socket_;
  int rx_socket_;
  struct sockaddr_in transmit_address_;
  std::atomic<bool> stopping_;
  std::thread receive_thread_;

  std::mutex counter_mutex_;
  std::uint32_t sequence_;
  std::uint32_t message_id_;
  std::uint64_t session_id_;

  ros::Publisher raw_pub_;
  ros::Publisher position_pub_;
  ros::Publisher gnss_raw_pub_;
  ros::Publisher serialized_ros_pub_;
  ros::Publisher latency_pub_;
  ros::Publisher identity_status_pub_;
  ros::Subscriber raw_sub_;
  ros::Subscriber position_sub_;
  ros::Subscriber gnss_raw_sub_;
  ros::Subscriber serialized_ros_sub_;

  std::map<std::string, std::string> alias_to_uid_;
  std::map<std::string, std::string> uid_to_alias_;
  std::map<std::string, std::pair<std::uint64_t, ros::WallTime> >
      uid_sessions_;
  std::set<std::string> identity_conflicts_;
  std::map<MessageKey, ReassemblyEntry> reassembly_;
  std::map<MessageKey, ros::WallTime> seen_messages_;
  std::deque<SeenRecord> seen_order_;
};

}  // namespace v2x_obu_bridge

int main(int argc, char** argv) {
  ros::init(argc, argv, "obu_udp_bridge");
  try {
    v2x_obu_bridge::ObuUdpBridgeCpp bridge;
    ros::spin();
    bridge.shutdown();
  } catch (const std::exception& exception) {
    ROS_FATAL_STREAM("Cannot start V2X C++ bridge: " << exception.what());
    return 1;
  }
  return 0;
}
