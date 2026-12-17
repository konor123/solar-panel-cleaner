#include "spc_hw_bridge/imu.hpp"
#include "spc_hw_bridge/camera.hpp"

#include <gtest/gtest.h>

namespace
{
using spc_hw_bridge::ImuParser;

// IMU760 V1.3 manual, section 3.1.1, including the published CK1/CK2.
const std::vector<uint8_t> sample{
  0x59,0x53,0x40,0x92,0x58,0x10,0x0c,0x3b,0x21,0xfe,0xff,0x89,0x2c,0xfe,0xff,
  0x59,0x9c,0x6a,0xff,0x20,0x0c,0xd1,0xa2,0x02,0x00,0xfa,0xb1,0x05,0x00,0x38,
  0xd0,0x00,0x00,0x30,0x0c,0x20,0xff,0xf1,0x07,0xd0,0xa0,0xea,0xf4,0xc0,0x8e,
  0xc6,0xef,0x31,0x0c,0xb4,0x08,0x02,0x00,0xa2,0x29,0xfd,0xff,0xb8,0xd8,0xfb,
  0xff,0x40,0x0c,0xcb,0xe4,0xf4,0xff,0xb1,0xbe,0x09,0x00,0x30,0x32,0xb6,0xf6,
  0x41,0x10,0xd4,0x31,0x03,0x00,0x4d,0xec,0xff,0xff,0x86,0xe5,0xff,0xff,0xa9,
  0x14,0xf1,0xff,0x12,0xf3};

TEST(Imu760, ManualVectorAcrossEverySplit)
{
  for (size_t split = 0; split < sample.size(); ++split) {
    ImuParser parser;
    EXPECT_TRUE(parser.feed(sample.data(), split).empty());
    auto frames = parser.feed(sample.data() + split, sample.size() - split);
    ASSERT_EQ(frames.size(), 1u);
    const auto & imu = frames.front().message;
    EXPECT_EQ(imu.header.frame_id, "imu760");
    EXPECT_NEAR(imu.linear_acceleration.x, -0.122565, 1e-9);
    EXPECT_NEAR(imu.angular_velocity.y, -0.373242 * 3.141592653589793 / 180, 1e-12);
    EXPECT_GT(imu.linear_acceleration.z, 9.0);
    EXPECT_EQ(imu.orientation_covariance[0], -1);
    EXPECT_FALSE(frames.front().sample_us);
  }
}

void checksum(std::vector<uint8_t> & bytes)
{
  uint8_t a = 0, b = 0;
  for (size_t i = 2; i + 2 < bytes.size(); ++i) {a += bytes[i]; b += a;}
  bytes[bytes.size() - 2] = a;
  bytes.back() = b;
}

TEST(Imu760, RejectsDamagedChecksumMalformedAndMissingFieldsThenRecovers)
{
  ImuParser parser;
  auto bad = sample;
  bad.back() ^= 1;
  EXPECT_TRUE(parser.feed(bad.data(), bad.size()).empty());
  for (const uint8_t wrong_id : {0x20, 0x7f}) {
    bad = sample;
    bad[5] = wrong_id;
    checksum(bad);
    EXPECT_TRUE(parser.feed(bad.data(), bad.size()).empty());
  }
  bad = sample;
  bad[6] = 250;
  checksum(bad);
  EXPECT_TRUE(parser.feed(bad.data(), bad.size()).empty());
  EXPECT_EQ(parser.rejected(), 4u);
  EXPECT_EQ(parser.feed(sample.data(), sample.size()).size(), 1u);
}

TEST(Imu760, DuplicateGapAndSequenceWrap)
{
  ImuParser parser;
  auto packet = sample;
  auto feed = [&](unsigned tid) {
    packet[2] = static_cast<uint8_t>(tid);
    packet[3] = static_cast<uint8_t>(tid >> 8);
    checksum(packet);
    return parser.feed(packet.data(), packet.size());
  };
  EXPECT_EQ(feed(60000).size(), 1u);
  EXPECT_EQ(feed(1).size(), 1u);
  EXPECT_TRUE(feed(1).empty());
  EXPECT_EQ(feed(3).size(), 1u);
  EXPECT_EQ(parser.rejected(), 1u);
  EXPECT_EQ(parser.missed(), 1u);
  EXPECT_THROW(feed(2), std::runtime_error);
}

TEST(Imu760, AcquiresUnsignedSampleTicks)
{
  auto timed = sample;
  timed[4] += 6;
  timed.insert(timed.end() - 2, {0x51, 4, 0x78, 0x56, 0x34, 0xf2});
  checksum(timed);
  ImuParser parser;
  auto frames = parser.feed(timed.data(), timed.size());
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames.front().sample_us, 0xf2345678u);
}

TEST(Imu760, BatchTimingRolloverAndHostFallback)
{
  spc_hw_bridge::ImuClock clock;
  std::vector<spc_hw_bridge::ImuSample> samples(2);
  samples[0].sample_us = 0xfffffff0;
  samples[1].sample_us = 0x10;
  clock.stamp(samples, 2000000000);
  EXPECT_EQ(samples[0].message.header.stamp.sec, 1);
  EXPECT_EQ(samples[0].message.header.stamp.nanosec, 999968000u);
  EXPECT_EQ(samples[1].message.header.stamp.sec, 2);
  EXPECT_EQ(samples[1].message.header.stamp.nanosec, 0u);
  samples.resize(1);
  samples[0].sample_us.reset();
  clock.stamp(samples, 2010000000);
  EXPECT_EQ(samples[0].message.header.stamp.nanosec, 10000000u);
  samples[0].sample_us = 0x0f;
  EXPECT_THROW(clock.stamp(samples, 2020000000), std::runtime_error);
}
TEST(Imu760, ImprovedArrivalBoundDropsOnlyOverlappingSamples)
{
  spc_hw_bridge::ImuClock clock;
  std::vector<spc_hw_bridge::ImuSample> samples(1);
  samples[0].sample_us = 100;
  ASSERT_EQ(clock.stamp(samples, 1000000), 0u);
  samples.resize(3);
  samples[0].sample_us = 200;
  samples[1].sample_us = 300;
  samples[2].sample_us = 400;
  EXPECT_EQ(clock.stamp(samples, 1150000), 1u);
  ASSERT_EQ(samples.size(), 2u);
  EXPECT_EQ(samples[0].message.header.stamp.nanosec, 1050000u);
  EXPECT_EQ(samples[1].message.header.stamp.nanosec, 1150000u);
}

TEST(CameraTime, RequiresMonotonicExposureAndPreservesAcquisitionDelay)
{
  v4l2_buffer b{};
  b.timestamp.tv_sec = 1;
  b.timestamp.tv_usec = 125000;
  b.flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC | V4L2_BUF_FLAG_TSTAMP_SRC_SOE;
  EXPECT_EQ(spc_hw_bridge::exposure_ns(b, 1250000000, 9250000000), 9125000000);
  EXPECT_THROW(spc_hw_bridge::exposure_ns(b, 1000000000, 9000000000), std::runtime_error);
  for (const auto flags : {V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC, V4L2_BUF_FLAG_TSTAMP_SRC_SOE}) {
    b.flags = flags;
    EXPECT_THROW(spc_hw_bridge::exposure_ns(b, 1250000000, 9250000000), std::runtime_error);
  }
}
}  // namespace
