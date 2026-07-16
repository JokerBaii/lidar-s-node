#pragma once

#include <cstddef>
#include <string>
#include <utility>

#include "depth_camera_pkg/types.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace depth_camera_pkg
{

struct Rgb8
{
  u8 r = 0U;
  u8 g = 0U;
  u8 b = 0U;
};

bool isSupportedDepthEncoding(const std::string & encoding);

bool isSupportedColorEncoding(const std::string & encoding);

std::pair<std::size_t, std::size_t> countSampleGrid(u32 width, u32 height, int step);

int computeEffectivePixelStep(
  u32 width,
  u32 height,
  int requested_step,
  std::size_t max_points);

bool readDepthMeters(
  const sensor_msgs::msg::Image & image,
  int u,
  int v,
  double depth_scale,
  float & depth_m);

bool readColorRgb(
  const sensor_msgs::msg::Image & image,
  int u,
  int v,
  Rgb8 & rgb);

bool shiftedPixelInBounds(
  u32 width,
  u32 height,
  double pixel_u,
  double pixel_v,
  double shift_u_px,
  double shift_v_px,
  int & shifted_u,
  int & shifted_v);

}  // namespace depth_camera_pkg
