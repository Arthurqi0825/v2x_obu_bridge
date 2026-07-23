#include "v2x_obu_bridge/wire_protocol.hpp"

#include <gtest/gtest.h>

#include <cstdint>
#include <string>
#include <vector>

namespace wire = v2x_obu_bridge::wire;

namespace {

std::vector<std::uint8_t> fromHex(const std::string& text) {
  std::vector<std::uint8_t> output;
  output.reserve(text.size() / 2U);
  for (std::size_t index = 0U; index < text.size(); index += 2U) {
    output.push_back(static_cast<std::uint8_t>(
        std::stoul(text.substr(index, 2U), NULL, 16)));
  }
  return output;
}

wire::Envelope fixedEnvelope() {
  wire::Envelope envelope;
  envelope.type = wire::kPosition;
  envelope.priority = 1U;
  envelope.sequence = 0x01020304U;
  envelope.message_id = 0x05060708U;
  envelope.send_time_ns = 0x0102030405060708ULL;
  envelope.session_id = 0x1112131415161718ULL;
  envelope.ttl_ms = 1000U;
  envelope.sender_id = "car";
  envelope.sender_uid = "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa";
  return envelope;
}

}  // namespace

TEST(WireProtocol, CrcMatchesZlibReference) {
  const std::string input = "123456789";
  const std::vector<std::uint8_t> bytes(input.begin(), input.end());
  EXPECT_EQ(0xcbf43926U, wire::crc32(bytes));
}

TEST(WireProtocol, MatchesPythonStructReferenceVector) {
  const std::vector<std::uint8_t> payload = {0U, 1U, 2U};
  std::vector<std::vector<std::uint8_t> > datagrams;
  std::string error;
  ASSERT_TRUE(wire::encodeFragments(fixedEnvelope(),
                                    payload,
                                    200U,
                                    32U,
                                    &datagrams,
                                    &error))
      << error;
  ASSERT_EQ(1U, datagrams.size());

  const std::vector<std::uint8_t> expected = fromHex(
      "5632584305010001010203040506070801020304050607081112131415161718"
      "000003e800000001000000030854897f00030020000000006361726161616161"
      "616161616161616161616161616161616161616161616161616161000102");
  EXPECT_EQ(expected, datagrams[0]);

  wire::Fragment fragment;
  ASSERT_TRUE(
      wire::parseFragment(datagrams[0], 1024U, 32U, &fragment, &error))
      << error;
  EXPECT_EQ(wire::kPosition, fragment.envelope.type);
  EXPECT_EQ(0x01020304U, fragment.envelope.sequence);
  EXPECT_EQ(0x05060708U, fragment.envelope.message_id);
  EXPECT_EQ(0x0102030405060708ULL, fragment.envelope.send_time_ns);
  EXPECT_EQ(0x1112131415161718ULL, fragment.envelope.session_id);
  EXPECT_EQ("car", fragment.envelope.sender_id);
  EXPECT_EQ("aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa",
            fragment.envelope.sender_uid);
  EXPECT_TRUE(wire::validatePayload(fragment, fragment.payload, &error))
      << error;
}

TEST(WireProtocol, FragmentsAndDetectsCorruption) {
  std::vector<std::uint8_t> payload(900U);
  for (std::size_t index = 0U; index < payload.size(); ++index) {
    payload[index] = static_cast<std::uint8_t>(index % 251U);
  }
  std::vector<std::vector<std::uint8_t> > datagrams;
  std::string error;
  ASSERT_TRUE(wire::encodeFragments(fixedEnvelope(),
                                    payload,
                                    180U,
                                    1024U,
                                    &datagrams,
                                    &error))
      << error;
  ASSERT_GT(datagrams.size(), 1U);

  std::vector<std::vector<std::uint8_t> > parts(datagrams.size());
  wire::Fragment final_fragment;
  for (std::vector<std::vector<std::uint8_t> >::reverse_iterator it =
           datagrams.rbegin();
       it != datagrams.rend();
       ++it) {
    wire::Fragment fragment;
    ASSERT_TRUE(wire::parseFragment(*it, 2048U, 1024U, &fragment, &error))
        << error;
    parts[fragment.fragment_index] = fragment.payload;
    final_fragment = fragment;
  }
  std::vector<std::uint8_t> reassembled;
  for (std::size_t index = 0U; index < parts.size(); ++index) {
    reassembled.insert(
        reassembled.end(), parts[index].begin(), parts[index].end());
  }
  EXPECT_EQ(payload, reassembled);
  EXPECT_TRUE(wire::validatePayload(final_fragment, reassembled, &error))
      << error;

  reassembled[0] ^= 0xffU;
  EXPECT_FALSE(wire::validatePayload(final_fragment, reassembled, &error));
  EXPECT_EQ("payload CRC32 mismatch", error);
}

TEST(WireProtocol, RejectsInvalidIdentityAndLimits) {
  wire::Envelope envelope = fixedEnvelope();
  envelope.sender_uid = "duplicate";
  const std::vector<std::uint8_t> payload(10U, 7U);
  std::vector<std::vector<std::uint8_t> > datagrams;
  std::string error;
  EXPECT_FALSE(wire::encodeFragments(
      envelope, payload, 200U, 10U, &datagrams, &error));
  EXPECT_EQ("sender UID is invalid", error);
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
