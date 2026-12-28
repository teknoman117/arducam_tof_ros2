// SPDX-License-Identifier: Apache-2.0
//
// The validity rules and the projection are adapted from Arducam's ROS 2 publisher in Python,
// arducam_rclpy_tof_pointcloud (https://github.com/ArduCAM/Arducam_tof_camera, Apache-2.0),
// rewritten in C++.
#include "projection.hpp"

#include <limits>
#include <stdexcept>

namespace arducam_tof_ros2
{
namespace
{

constexpr float kMillimetresPerMetre = 1000.0F;

std::vector<float> ray_factors(std::size_t count, double focal_length)
{
  std::vector<float> factors(count);
  const double centre = static_cast<double>(count) / 2.0;
  for (std::size_t i = 0; i < count; ++i) {
    factors[i] = static_cast<float>((static_cast<double>(i) - centre) / focal_length);
  }
  return factors;
}

}  // namespace

void Projector::configure(std::size_t width, std::size_t height, const Intrinsics & intrinsics)
{
  if (!(intrinsics.fx > 0.0) || !(intrinsics.fy > 0.0)) {
    throw std::invalid_argument("the camera reports a focal length that is not positive");
  }
  if (
    width == x_factor_.size() && height == y_factor_.size() && intrinsics.fx == intrinsics_.fx &&
    intrinsics.fy == intrinsics_.fy) {
    return;
  }
  x_factor_ = ray_factors(width, intrinsics.fx);
  y_factor_ = ray_factors(height, intrinsics.fy);
  intrinsics_ = intrinsics;
  ++recomputations_;
}

std::size_t Projector::project(
  const DepthImage & image, float confidence_threshold, float * points) const noexcept
{
  const float * depth = image.depth_mm;
  const float * confidence = image.confidence;
  float * out = points;
  for (std::size_t v = 0; v < image.height; ++v) {
    const float y_factor = y_factor_[v];
    for (std::size_t u = 0; u < image.width; ++u, ++depth, ++confidence) {
      // Written so that a NaN confidence passes and a NaN depth does not, as in Arducam's node.
      if (
        *confidence < confidence_threshold ||
        !(*depth > 0.0F && *depth <= std::numeric_limits<float>::max())) {
        continue;
      }
      const float z = *depth / kMillimetresPerMetre;
      out[0] = x_factor_[u] * z;
      out[1] = y_factor * z;
      out[2] = z;
      out += 3;
    }
  }
  return static_cast<std::size_t>(out - points) / 3;
}

void depth_to_metres(const DepthImage & image, float confidence_threshold, float * depth_m) noexcept
{
  for (std::size_t i = 0; i < image.size(); ++i) {
    depth_m[i] =
      image.confidence[i] < confidence_threshold ? 0.0F : image.depth_mm[i] / kMillimetresPerMetre;
  }
}

}  // namespace arducam_tof_ros2
