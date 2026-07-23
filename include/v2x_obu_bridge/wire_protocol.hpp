#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace v2x_obu_bridge {
namespace wire {

static const std::size_t kHeaderSize = 56U;
static const std::uint8_t kVersion = 5U;
static const std::uint8_t kFlagFragmented = 0x01U;

enum MessageType {
  kRaw = 0,
  kPosition = 1,
  kGnssRaw = 2,
  kSerializedRos = 3
};

struct Envelope {
  std::uint8_t type;
  std::uint8_t priority;
  std::uint32_t sequence;
  std::uint32_t message_id;
  std::uint64_t send_time_ns;
  std::uint64_t session_id;
  std::uint32_t ttl_ms;
  std::string sender_id;
  std::string sender_uid;
  std::string target_id;
  std::string target_uid;

  Envelope();
};

struct Fragment {
  Envelope envelope;
  std::uint8_t flags;
  std::uint16_t fragment_index;
  std::uint16_t fragment_count;
  std::uint32_t total_length;
  std::uint32_t checksum;
  std::vector<std::uint8_t> payload;

  Fragment();
};

std::uint32_t crc32(const std::uint8_t* data, std::size_t size);
std::uint32_t crc32(const std::vector<std::uint8_t>& data);

bool isValidUid(const std::string& value);

bool encodeFragments(const Envelope& envelope,
                     const std::vector<std::uint8_t>& payload,
                     std::size_t max_datagram_bytes,
                     std::size_t max_fragments,
                     std::vector<std::vector<std::uint8_t> >* datagrams,
                     std::string* error);

bool parseFragment(const std::vector<std::uint8_t>& datagram,
                   std::size_t max_message_bytes,
                   std::size_t max_fragments,
                   Fragment* fragment,
                   std::string* error);

bool validatePayload(const Fragment& fragment,
                     const std::vector<std::uint8_t>& payload,
                     std::string* error);

}  // namespace wire
}  // namespace v2x_obu_bridge
