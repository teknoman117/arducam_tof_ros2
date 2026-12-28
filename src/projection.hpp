// SPDX-License-Identifier: Apache-2.0
#ifndef PROJECTION_HPP_
#define PROJECTION_HPP_

#include <cstddef>
#include <vector>

namespace arducam_tof_ros2
{

// Focal lengths in pixels. The principal point is not here: like Arducam's node, the projection
// uses the image centre, not the camera's own cx and cy.
struct Intrinsics
{
  double fx = 0.0;
  double fy = 0.0;
};

// A depth image in the SDK's units, row-major. The pointers are not owned.
struct DepthImage
{
  const float * depth_mm = nullptr;
  const float * confidence = nullptr;
  std::size_t width = 0;
  std::size_t height = 0;

  std::size_t size() const noexcept { return width * height; }
};

// Depth image to points in optical coordinates (x right, y down, z forward), in metres.
class Projector
{
public:
  // Computes the x/z and y/z factors of each column and row, unless they are current.
  // Throws std::invalid_argument for focal lengths that are not positive.
  void configure(std::size_t width, std::size_t height, const Intrinsics & intrinsics);

  // Writes x, y, z of every valid pixel, in row-major order, and returns the number of points.
  // Valid: confidence not below the threshold, depth positive and finite. The image must have the
  // configured size, and 'points' room for 3 * image.size() values.
  std::size_t project(
    const DepthImage & image, float confidence_threshold, float * points) const noexcept;

  // How often the factors were computed (for the tests).
  std::size_t recomputations() const noexcept { return recomputations_; }

private:
  Intrinsics intrinsics_;
  std::vector<float> x_factor_;  // per column: (u - width / 2) / fx
  std::vector<float> y_factor_;  // per row: (v - height / 2) / fy
  std::size_t recomputations_ = 0;
};

// Millimetres to metres, with 0 where the confidence is below the threshold. Every other value is
// passed on as it is (also negative or NaN). 'depth_m' has room for image.size() values.
void depth_to_metres(
  const DepthImage & image, float confidence_threshold, float * depth_m) noexcept;

}  // namespace arducam_tof_ros2

#endif  // PROJECTION_HPP_
