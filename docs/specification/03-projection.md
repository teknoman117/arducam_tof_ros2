# 3. Projection

**Owns:** `src/projection.hpp`, `src/projection.cpp`. **Needs:** nothing, not even ROS.

Turns the SDK's depth image into points and into a depth image in metres. It runs for every frame
(43 200 pixels, 30 times a second), so it allocates nothing per frame.

## Interface

```cpp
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
```

## Input

Two row-major `float` images of the same size: depth in millimetres, and confidence. Pixel `(u, v)`,
column `u` and row `v`, is at index `v * width + u`.

## `Projector::configure`

- Throws `std::invalid_argument` unless both focal lengths are greater than 0. NaN must throw too, so
  test `!(fx > 0)`, not `fx <= 0`.
- Returns at once if size and focal lengths are the current ones.
- Else computes, in `double`, and stores as `float`:
  - `x_factor[u] = (u - width / 2.0) / fx`
  - `y_factor[v] = (v - height / 2.0) / fy`
- `width / 2.0` is not an integer division: an odd size has its centre between two pixels.

*Why the image centre, not the camera's `cx` and `cy`:* Arducam's node does it, and the clouds must
be the same.

## `Projector::project`

For each pixel in row-major order, skip it if

- `confidence < threshold`, or
- depth is not greater than 0, or is infinite or NaN.

Else append `z = depth / 1000`, `x = x_factor[u] * z`, `y = y_factor[v] * z`, all in `float`, in the
order x, y, z. Return the number of points.

- A confidence equal to the threshold is valid.
- A NaN confidence is valid (`NaN < threshold` is false), as in Arducam's node.
- `project()` does not check that the image has the configured size. The caller calls `configure()`
  with the image's size first.

## `depth_to_metres`

`confidence < threshold` gives 0. Every other pixel gives `depth / 1000`, also if it is negative,
infinite or NaN. *Why:* the depth image has every pixel, and Arducam's node filters it by confidence
only.

## Acceptance

`test_projection` passes. It checks:

- 4 × 2 pixels with `fx = 2`, `fy = 4`: exact values, row-major order.
- 3 × 1 pixels with focal lengths 1: `x` is −1.5, −0.5, 0.5 at 1 m, and `y` −0.5.
- With threshold 30: confidence 29.9, and depths 0, −5, NaN and infinity are dropped. Confidence 30
  and NaN are kept.
- No valid pixel gives 0 points.
- `recomputations()` counts one more only when the size or a focal length changes. 4 × 2 and 2 × 4
  are different sizes.
- Focal lengths of 0, −1 and NaN throw.
- `depth_to_metres` keeps a negative and a NaN depth of sufficient confidence.
