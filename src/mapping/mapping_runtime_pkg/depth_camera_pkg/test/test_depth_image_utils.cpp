#include <cstring>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "depth_camera_pkg/depth_image_utils.hpp"
#include "gtest/gtest.h"
#include "sensor_msgs/image_encodings.hpp"

namespace depth_camera_pkg
{
namespace
{

sensor_msgs::msg::Image makeImage(
  const std::string & encoding,
  u32 width,
  u32 height,
  u32 step,
  std::vector<u8> data,
  bool big_endian = false)
{
  sensor_msgs::msg::Image image;
  image.encoding = encoding;
  image.width = width;
  image.height = height;
  image.step = step;
  image.is_bigendian = big_endian ? 1U : 0U;
  image.data = std::move(data);
  return image;
}

std::vector<u8> floatBytes(float value)
{
  std::vector<u8> bytes(sizeof(float));
  std::memcpy(bytes.data(), &value, sizeof(value));
  return bytes;
}

TEST(DepthImageUtilsTest, SupportsExpectedEncodings)
{
  EXPECT_TRUE(isSupportedDepthEncoding(sensor_msgs::image_encodings::TYPE_16UC1));
  EXPECT_TRUE(isSupportedDepthEncoding(sensor_msgs::image_encodings::TYPE_32FC1));
  EXPECT_FALSE(isSupportedDepthEncoding(sensor_msgs::image_encodings::RGB8));

  EXPECT_TRUE(isSupportedColorEncoding(sensor_msgs::image_encodings::RGB8));
  EXPECT_TRUE(isSupportedColorEncoding(sensor_msgs::image_encodings::BGR8));
  EXPECT_TRUE(isSupportedColorEncoding(sensor_msgs::image_encodings::MONO8));
  EXPECT_FALSE(isSupportedColorEncoding(sensor_msgs::image_encodings::TYPE_16UC1));
}

TEST(DepthImageUtilsTest, Reads16UC1LittleAndBigEndianDepth)
{
  float depth_m = 0.0F;
  const auto little = makeImage("16UC1", 2U, 1U, 4U, {0xE8U, 0x03U, 0x00U, 0x00U});
  ASSERT_TRUE(readDepthMeters(little, 0, 0, 0.001, depth_m));
  EXPECT_FLOAT_EQ(depth_m, 1.0F);
  EXPECT_FALSE(readDepthMeters(little, 1, 0, 0.001, depth_m));

  const auto big = makeImage("16UC1", 1U, 1U, 2U, {0x07U, 0xD0U}, true);
  ASSERT_TRUE(readDepthMeters(big, 0, 0, 0.001, depth_m));
  EXPECT_FLOAT_EQ(depth_m, 2.0F);
}

TEST(DepthImageUtilsTest, Reads32FC1DepthAndRejectsInvalidValues)
{
  float depth_m = 0.0F;
  auto valid_bytes = floatBytes(3.25F);
  const auto valid = makeImage("32FC1", 1U, 1U, 4U, std::move(valid_bytes));
  ASSERT_TRUE(readDepthMeters(valid, 0, 0, 1.0, depth_m));
  EXPECT_FLOAT_EQ(depth_m, 3.25F);

  auto invalid_bytes = floatBytes(std::numeric_limits<float>::quiet_NaN());
  const auto invalid = makeImage("32FC1", 1U, 1U, 4U, std::move(invalid_bytes));
  EXPECT_FALSE(readDepthMeters(invalid, 0, 0, 1.0, depth_m));
}

TEST(DepthImageUtilsTest, ReadsRgbBgrAndMonoColors)
{
  Rgb8 rgb;
  const auto rgb_image = makeImage("rgb8", 1U, 1U, 3U, {10U, 20U, 30U});
  ASSERT_TRUE(readColorRgb(rgb_image, 0, 0, rgb));
  EXPECT_EQ(rgb.r, 10U);
  EXPECT_EQ(rgb.g, 20U);
  EXPECT_EQ(rgb.b, 30U);

  const auto bgr_image = makeImage("bgr8", 1U, 1U, 3U, {30U, 20U, 10U});
  ASSERT_TRUE(readColorRgb(bgr_image, 0, 0, rgb));
  EXPECT_EQ(rgb.r, 10U);
  EXPECT_EQ(rgb.g, 20U);
  EXPECT_EQ(rgb.b, 30U);

  const auto mono_image = makeImage("mono8", 1U, 1U, 1U, {42U});
  ASSERT_TRUE(readColorRgb(mono_image, 0, 0, rgb));
  EXPECT_EQ(rgb.r, 42U);
  EXPECT_EQ(rgb.g, 42U);
  EXPECT_EQ(rgb.b, 42U);
}

TEST(DepthImageUtilsTest, ComputesEffectivePixelStepFromPointBudget)
{
  EXPECT_EQ(computeEffectivePixelStep(4U, 3U, 1, 4U), 2);
  EXPECT_EQ(computeEffectivePixelStep(4U, 3U, 3, 4U), 3);
  EXPECT_EQ(computeEffectivePixelStep(4U, 3U, 0, 0U), 1);
}

TEST(DepthImageUtilsTest, AppliesResidualPixelShiftWithinBounds)
{
  int shifted_u = 0;
  int shifted_v = 0;
  ASSERT_TRUE(shiftedPixelInBounds(640U, 480U, 100.4, 50.6, 24.0, -1.0, shifted_u, shifted_v));
  EXPECT_EQ(shifted_u, 124);
  EXPECT_EQ(shifted_v, 50);

  EXPECT_FALSE(shiftedPixelInBounds(640U, 480U, 0.0, 0.0, -2.0, 0.0, shifted_u, shifted_v));
  EXPECT_FALSE(shiftedPixelInBounds(0U, 480U, 10.0, 10.0, 0.0, 0.0, shifted_u, shifted_v));
}

}  // namespace
}  // namespace depth_camera_pkg
