// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

#include "projection.hpp"

using arducam_tof_ros2::depth_to_metres;
using arducam_tof_ros2::DepthImage;
using arducam_tof_ros2::Intrinsics;
using arducam_tof_ros2::Projector;

namespace
{

constexpr float kNan = std::numeric_limits<float>::quiet_NaN();
constexpr float kInfinity = std::numeric_limits<float>::infinity();

struct Image
{
  Image(std::size_t w, std::size_t h, std::vector<float> d, std::vector<float> c)
  : width(w), height(h), depth(std::move(d)), confidence(std::move(c))
  {
  }
  DepthImage view() const { return {depth.data(), confidence.data(), width, height}; }

  std::size_t width;
  std::size_t height;
  std::vector<float> depth;
  std::vector<float> confidence;
};

std::vector<float> project(Projector & projector, const Image & image, float threshold = 30.0F)
{
  std::vector<float> points(3 * image.view().size());
  points.resize(3 * projector.project(image.view(), threshold, points.data()));
  return points;
}

}  // namespace

TEST(Projection, UsesTheImageCentreAndKeepsRowMajorOrder)
{
  Projector projector;
  projector.configure(4, 2, {2.0, 4.0});
  const Image image(
    4, 2, {1000, 1000, 1000, 1000, 2000, 2000, 2000, 2000}, std::vector<float>(8, 100));
  // x = (u - 2) * z / 2, y = (v - 1) * z / 4
  const std::vector<float> expected = {-1.0F, -0.25F, 1.0F,   -0.5F, -0.25F, 1.0F, 0.0F, -0.25F,
                                       1.0F,  0.5F,   -0.25F, 1.0F,  -2.0F,  0.0F, 2.0F, -1.0F,
                                       0.0F,  2.0F,   0.0F,   0.0F,  2.0F,   1.0F, 0.0F, 2.0F};
  EXPECT_EQ(project(projector, image), expected);
}

TEST(Projection, OddSizeHasTheCentreBetweenPixels)
{
  Projector projector;
  projector.configure(3, 1, {1.0, 1.0});
  const Image image(3, 1, {1000, 1000, 1000}, {99, 99, 99});
  const std::vector<float> expected = {-1.5F, -0.5F, 1.0F, -0.5F, -0.5F, 1.0F, 0.5F, -0.5F, 1.0F};
  EXPECT_EQ(project(projector, image), expected);
}

TEST(Projection, DropsInvalidPixels)
{
  Projector projector;
  projector.configure(8, 1, {1.0, 1.0});
  // valid, low confidence, zero, negative, NaN, infinite, at the threshold, NaN confidence
  const Image image(
    8, 1, {1000, 1000, 0, -5, kNan, kInfinity, 3000, 4000}, {31, 29.9F, 99, 99, 99, 99, 30, kNan});
  const auto points = project(projector, image);
  ASSERT_EQ(points.size(), 9U);
  EXPECT_FLOAT_EQ(points[2], 1.0F);
  EXPECT_FLOAT_EQ(points[5], 3.0F);
  EXPECT_FLOAT_EQ(points[8], 4.0F);
}

TEST(Projection, AllInvalidGivesNoPoints)
{
  Projector projector;
  projector.configure(2, 2, {1.0, 1.0});
  EXPECT_TRUE(project(projector, Image(2, 2, {1, 2, 3, 4}, {0, 0, 0, 0})).empty());
}

TEST(Projection, RecomputesTheFactorsOnlyOnChange)
{
  Projector projector;
  projector.configure(4, 2, {2.0, 4.0});
  projector.configure(4, 2, {2.0, 4.0});
  EXPECT_EQ(projector.recomputations(), 1U);
  projector.configure(4, 2, {2.5, 4.0});
  EXPECT_EQ(projector.recomputations(), 2U);
  projector.configure(4, 2, {2.5, 4.5});
  EXPECT_EQ(projector.recomputations(), 3U);
  projector.configure(2, 4, {2.5, 4.5});
  EXPECT_EQ(projector.recomputations(), 4U);
}

TEST(Projection, RejectsFocalLengthsThatAreNotPositive)
{
  Projector projector;
  EXPECT_THROW(projector.configure(4, 2, {0.0, 1.0}), std::invalid_argument);
  EXPECT_THROW(projector.configure(4, 2, {1.0, -1.0}), std::invalid_argument);
  EXPECT_THROW(projector.configure(4, 2, {std::nan(""), 1.0}), std::invalid_argument);
}

TEST(DepthToMetres, ClearsOnlyPixelsWithLowConfidence)
{
  const Image image(5, 1, {1234, 1000, -5, kNan, 500}, {30, 29, 99, 99, 0});
  std::vector<float> metres(5);
  depth_to_metres(image.view(), 30.0F, metres.data());
  EXPECT_EQ(metres[0], 1234.0F / 1000.0F);
  EXPECT_EQ(metres[1], 0.0F);
  EXPECT_EQ(metres[2], -5.0F / 1000.0F);
  EXPECT_TRUE(std::isnan(metres[3]));
  EXPECT_EQ(metres[4], 0.0F);
}
