#include <gtest/gtest.h>

#include "em_line_sensor/eml_protocol.hpp"

TEST(EmlProtocol, ChecksumHexUsesXorOfPayloadBytes)
{
  EXPECT_EQ(em_line_sensor::checksum_hex("EML,1,1,-3,87,2120,284,1791,46"), "66");
}

TEST(EmlProtocol, ParsesValidFrame)
{
  const auto frame = em_line_sensor::parse_eml_line("$EML,1,1,-3,87,2120,284,1791,46*66\r\n");

  ASSERT_TRUE(frame);
  const auto value = *frame;
  EXPECT_EQ(value.seq, 1u);
  EXPECT_TRUE(value.detected);
  EXPECT_EQ(value.error, -3);
  EXPECT_EQ(value.position, 87);
  EXPECT_EQ(value.sum, 2120);
  EXPECT_EQ(value.left, 284);
  EXPECT_EQ(value.middle, 1791);
  EXPECT_EQ(value.right, 46);
  EXPECT_FALSE(value.has_rear);
}

TEST(EmlProtocol, ParsesVersionTwoFrameWithSynchronizedFrontAndRearReadings)
{
  const auto frame = em_line_sensor::parse_eml_line(
    "$EML2,645,1,-25,71,2101,614,1487,0,1,18,103,1940,201,1556,183*73\r\n");

  ASSERT_TRUE(frame);
  EXPECT_EQ(frame->seq, 645u);
  EXPECT_TRUE(frame->has_rear);
  EXPECT_TRUE(frame->detected);
  EXPECT_EQ(frame->error, -25);
  EXPECT_EQ(frame->position, 71);
  EXPECT_EQ(frame->sum, 2101u);
  EXPECT_EQ(frame->left, 614u);
  EXPECT_EQ(frame->middle, 1487u);
  EXPECT_EQ(frame->right, 0u);
  EXPECT_TRUE(frame->rear_detected);
  EXPECT_EQ(frame->rear_error, 18);
  EXPECT_EQ(frame->rear_position, 103);
  EXPECT_EQ(frame->rear_sum, 1940u);
  EXPECT_EQ(frame->rear_left, 201u);
  EXPECT_EQ(frame->rear_middle, 1556u);
  EXPECT_EQ(frame->rear_right, 183u);
}

TEST(EmlProtocol, RejectsEml2WithIncorrectFieldCountOrInvalidSensorValues)
{
  EXPECT_FALSE(em_line_sensor::parse_eml_line(
    "$EML2,645,1,-25,71,2101,614,1487,0,1,18,103,1940,201,1556*73"));
  EXPECT_FALSE(em_line_sensor::parse_eml_line(
    "$EML2,645,2,-25,71,2101,614,1487,0,1,18,103,1940,201,1556,183*73"));
}

TEST(EmlProtocol, RejectsOutOfRangeSequenceAndTrailingFrameBytes)
{
  const std::string payload = "EML2,4294967296,1,-25,71,2101,614,1487,0,1,18,103,1940,201,1556,183";
  const std::string frame = "$" + payload + "*" + em_line_sensor::checksum_hex(payload);
  EXPECT_FALSE(em_line_sensor::parse_eml_line(frame));
  EXPECT_FALSE(em_line_sensor::parse_eml_line(frame + "junk"));
}

TEST(EmlProtocol, RejectsBadChecksum)
{
  EXPECT_FALSE(em_line_sensor::parse_eml_line("$EML,1,1,-3,87,2120,284,1791,46*00"));
}

TEST(EmlProtocol, RejectsDebugOrNoiseLines)
{
  EXPECT_FALSE(em_line_sensor::parse_eml_line("EML det=1 pos=89 err=0 sum=2120 l=284 m=1791 r=46"));
  EXPECT_FALSE(em_line_sensor::parse_eml_line("ready"));
}
