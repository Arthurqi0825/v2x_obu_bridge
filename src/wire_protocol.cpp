#include "v2x_obu_bridge/wire_protocol.hpp"

#include <algorithm>
#include <limits>
#include <sstream>

namespace v2x_obu_bridge {
namespace wire {
namespace {

const std::uint8_t kMagic[4] = {'V', '2', 'X', 'C'};

void appendU16(std::vector<std::uint8_t>* output, std::uint16_t value) {
  output->push_back(static_cast<std::uint8_t>((value >> 8U) & 0xffU));
  output->push_back(static_cast<std::uint8_t>(value & 0xffU));
}

void appendU32(std::vector<std::uint8_t>* output, std::uint32_t value) {
  output->push_back(static_cast<std::uint8_t>((value >> 24U) & 0xffU));
  output->push_back(static_cast<std::uint8_t>((value >> 16U) & 0xffU));
  output->push_back(static_cast<std::uint8_t>((value >> 8U) & 0xffU));
  output->push_back(static_cast<std::uint8_t>(value & 0xffU));
}

void appendU64(std::vector<std::uint8_t>* output, std::uint64_t value) {
  appendU32(output, static_cast<std::uint32_t>(value >> 32U));
  appendU32(output, static_cast<std::uint32_t>(value & 0xffffffffULL));
}

bool readU16(const std::vector<std::uint8_t>& input,
             std::size_t offset,
             std::uint16_t* value) {
  if (offset + 2U > input.size()) {
    return false;
  }
  *value = static_cast<std::uint16_t>(
      (static_cast<std::uint16_t>(input[offset]) << 8U) |
      static_cast<std::uint16_t>(input[offset + 1U]));
  return true;
}

bool readU32(const std::vector<std::uint8_t>& input,
             std::size_t offset,
             std::uint32_t* value) {
  if (offset + 4U > input.size()) {
    return false;
  }
  *value = (static_cast<std::uint32_t>(input[offset]) << 24U) |
           (static_cast<std::uint32_t>(input[offset + 1U]) << 16U) |
           (static_cast<std::uint32_t>(input[offset + 2U]) << 8U) |
           static_cast<std::uint32_t>(input[offset + 3U]);
  return true;
}

bool readU64(const std::vector<std::uint8_t>& input,
             std::size_t offset,
             std::uint64_t* value) {
  std::uint32_t high = 0U;
  std::uint32_t low = 0U;
  if (!readU32(input, offset, &high) ||
      !readU32(input, offset + 4U, &low)) {
    return false;
  }
  *value = (static_cast<std::uint64_t>(high) << 32U) |
           static_cast<std::uint64_t>(low);
  return true;
}

void setError(const std::string& text, std::string* error) {
  if (error != NULL) {
    *error = text;
  }
}

bool identityFits(const std::string& value) {
  return value.size() <=
         static_cast<std::size_t>(std::numeric_limits<std::uint16_t>::max());
}

}  // namespace

Envelope::Envelope()
    : type(kRaw),
      priority(1U),
      sequence(0U),
      message_id(0U),
      send_time_ns(0U),
      session_id(0U),
      ttl_ms(0U) {}

Fragment::Fragment()
    : flags(0U),
      fragment_index(0U),
      fragment_count(0U),
      total_length(0U),
      checksum(0U) {}

std::uint32_t crc32(const std::uint8_t* data, std::size_t size) {
  std::uint32_t value = 0xffffffffU;
  for (std::size_t index = 0U; index < size; ++index) {
    value ^= static_cast<std::uint32_t>(data[index]);
    for (unsigned int bit = 0U; bit < 8U; ++bit) {
      const std::uint32_t mask =
          static_cast<std::uint32_t>(-(static_cast<std::int32_t>(value & 1U)));
      value = (value >> 1U) ^ (0xedb88320U & mask);
    }
  }
  return value ^ 0xffffffffU;
}

std::uint32_t crc32(const std::vector<std::uint8_t>& data) {
  return crc32(data.empty() ? NULL : &data[0], data.size());
}

bool isValidUid(const std::string& value) {
  if (value.size() != 32U) {
    return false;
  }
  for (std::string::const_iterator it = value.begin(); it != value.end(); ++it) {
    if (!(('0' <= *it && *it <= '9') || ('a' <= *it && *it <= 'f'))) {
      return false;
    }
  }
  return true;
}

bool encodeFragments(const Envelope& envelope,
                     const std::vector<std::uint8_t>& payload,
                     std::size_t max_datagram_bytes,
                     std::size_t max_fragments,
                     std::vector<std::vector<std::uint8_t> >* datagrams,
                     std::string* error) {
  if (datagrams == NULL) {
    setError("datagrams output is null", error);
    return false;
  }
  datagrams->clear();
  if (payload.empty()) {
    setError("payload is empty", error);
    return false;
  }
  if (!identityFits(envelope.sender_id) ||
      !identityFits(envelope.sender_uid) ||
      !identityFits(envelope.target_id) ||
      !identityFits(envelope.target_uid)) {
    setError("identity field exceeds uint16 length", error);
    return false;
  }
  if (!isValidUid(envelope.sender_uid)) {
    setError("sender UID is invalid", error);
    return false;
  }
  if (!envelope.target_uid.empty() && !isValidUid(envelope.target_uid)) {
    setError("target UID is invalid", error);
    return false;
  }
  if (payload.size() >
      static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max())) {
    setError("payload exceeds uint32 length", error);
    return false;
  }

  const std::size_t identity_bytes =
      envelope.sender_id.size() + envelope.sender_uid.size() +
      envelope.target_id.size() + envelope.target_uid.size();
  if (max_datagram_bytes <= kHeaderSize + identity_bytes) {
    setError("node identities leave no room for payload", error);
    return false;
  }
  const std::size_t capacity =
      max_datagram_bytes - kHeaderSize - identity_bytes;
  const std::size_t fragment_count =
      (payload.size() + capacity - 1U) / capacity;
  if (fragment_count == 0U || fragment_count > max_fragments ||
      fragment_count >
          static_cast<std::size_t>(std::numeric_limits<std::uint16_t>::max())) {
    setError("fragment count exceeds configured limit", error);
    return false;
  }

  const std::uint32_t checksum = crc32(payload);
  const std::uint8_t flags =
      fragment_count > 1U ? kFlagFragmented : 0U;
  datagrams->reserve(fragment_count);

  for (std::size_t index = 0U; index < fragment_count; ++index) {
    const std::size_t begin = index * capacity;
    const std::size_t end = std::min(begin + capacity, payload.size());
    std::vector<std::uint8_t> datagram;
    datagram.reserve(kHeaderSize + identity_bytes + end - begin);
    datagram.insert(datagram.end(), kMagic, kMagic + 4U);
    datagram.push_back(kVersion);
    datagram.push_back(envelope.type);
    datagram.push_back(flags);
    datagram.push_back(envelope.priority);
    appendU32(&datagram, envelope.sequence);
    appendU32(&datagram, envelope.message_id);
    appendU64(&datagram, envelope.send_time_ns);
    appendU64(&datagram, envelope.session_id);
    appendU32(&datagram, envelope.ttl_ms);
    appendU16(&datagram, static_cast<std::uint16_t>(index));
    appendU16(&datagram, static_cast<std::uint16_t>(fragment_count));
    appendU32(&datagram, static_cast<std::uint32_t>(payload.size()));
    appendU32(&datagram, checksum);
    appendU16(&datagram,
              static_cast<std::uint16_t>(envelope.sender_id.size()));
    appendU16(&datagram,
              static_cast<std::uint16_t>(envelope.sender_uid.size()));
    appendU16(&datagram,
              static_cast<std::uint16_t>(envelope.target_id.size()));
    appendU16(&datagram,
              static_cast<std::uint16_t>(envelope.target_uid.size()));
    datagram.insert(datagram.end(),
                    envelope.sender_id.begin(),
                    envelope.sender_id.end());
    datagram.insert(datagram.end(),
                    envelope.sender_uid.begin(),
                    envelope.sender_uid.end());
    datagram.insert(datagram.end(),
                    envelope.target_id.begin(),
                    envelope.target_id.end());
    datagram.insert(datagram.end(),
                    envelope.target_uid.begin(),
                    envelope.target_uid.end());
    datagram.insert(datagram.end(), payload.begin() + begin, payload.begin() + end);
    datagrams->push_back(datagram);
  }
  return true;
}

bool parseFragment(const std::vector<std::uint8_t>& datagram,
                   std::size_t max_message_bytes,
                   std::size_t max_fragments,
                   Fragment* fragment,
                   std::string* error) {
  if (fragment == NULL) {
    setError("fragment output is null", error);
    return false;
  }
  if (datagram.size() < kHeaderSize) {
    setError("packet is shorter than V2XC header", error);
    return false;
  }
  if (!std::equal(kMagic, kMagic + 4U, datagram.begin())) {
    setError("unknown wire magic", error);
    return false;
  }
  if (datagram[4U] != kVersion) {
    std::ostringstream stream;
    stream << "unsupported protocol version "
           << static_cast<unsigned int>(datagram[4U]);
    setError(stream.str(), error);
    return false;
  }

  fragment->envelope.type = datagram[5U];
  fragment->flags = datagram[6U];
  fragment->envelope.priority = datagram[7U];
  if (!readU32(datagram, 8U, &fragment->envelope.sequence) ||
      !readU32(datagram, 12U, &fragment->envelope.message_id) ||
      !readU64(datagram, 16U, &fragment->envelope.send_time_ns) ||
      !readU64(datagram, 24U, &fragment->envelope.session_id) ||
      !readU32(datagram, 32U, &fragment->envelope.ttl_ms) ||
      !readU16(datagram, 36U, &fragment->fragment_index) ||
      !readU16(datagram, 38U, &fragment->fragment_count) ||
      !readU32(datagram, 40U, &fragment->total_length) ||
      !readU32(datagram, 44U, &fragment->checksum)) {
    setError("truncated fixed header", error);
    return false;
  }

  std::uint16_t sender_length = 0U;
  std::uint16_t sender_uid_length = 0U;
  std::uint16_t target_length = 0U;
  std::uint16_t target_uid_length = 0U;
  if (!readU16(datagram, 48U, &sender_length) ||
      !readU16(datagram, 50U, &sender_uid_length) ||
      !readU16(datagram, 52U, &target_length) ||
      !readU16(datagram, 54U, &target_uid_length)) {
    setError("truncated identity header", error);
    return false;
  }
  const std::size_t payload_offset =
      kHeaderSize + sender_length + sender_uid_length +
      target_length + target_uid_length;
  if (payload_offset > datagram.size()) {
    setError("identity lengths exceed datagram", error);
    return false;
  }
  if (fragment->fragment_count == 0U ||
      fragment->fragment_count > max_fragments) {
    setError("invalid fragment count", error);
    return false;
  }
  if (fragment->fragment_index >= fragment->fragment_count) {
    setError("invalid fragment index", error);
    return false;
  }
  if (fragment->total_length == 0U ||
      fragment->total_length > max_message_bytes) {
    setError("invalid total payload length", error);
    return false;
  }
  if (datagram.size() - payload_offset > fragment->total_length) {
    setError("fragment payload exceeds total payload length", error);
    return false;
  }

  std::size_t cursor = kHeaderSize;
  fragment->envelope.sender_id.assign(
      datagram.begin() + cursor, datagram.begin() + cursor + sender_length);
  cursor += sender_length;
  fragment->envelope.sender_uid.assign(
      datagram.begin() + cursor,
      datagram.begin() + cursor + sender_uid_length);
  cursor += sender_uid_length;
  fragment->envelope.target_id.assign(
      datagram.begin() + cursor, datagram.begin() + cursor + target_length);
  cursor += target_length;
  fragment->envelope.target_uid.assign(
      datagram.begin() + cursor,
      datagram.begin() + cursor + target_uid_length);
  fragment->payload.assign(datagram.begin() + payload_offset, datagram.end());

  if (!isValidUid(fragment->envelope.sender_uid)) {
    setError("invalid sender UID", error);
    return false;
  }
  if (!fragment->envelope.target_uid.empty() &&
      !isValidUid(fragment->envelope.target_uid)) {
    setError("invalid target UID", error);
    return false;
  }
  return true;
}

bool validatePayload(const Fragment& fragment,
                     const std::vector<std::uint8_t>& payload,
                     std::string* error) {
  if (payload.size() != fragment.total_length) {
    setError("reassembled payload length mismatch", error);
    return false;
  }
  if (crc32(payload) != fragment.checksum) {
    setError("payload CRC32 mismatch", error);
    return false;
  }
  return true;
}

}  // namespace wire
}  // namespace v2x_obu_bridge
