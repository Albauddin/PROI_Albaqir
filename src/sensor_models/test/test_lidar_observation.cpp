#include <gtest/gtest.h>
#include <limits>
#include "sensor_models/lidar_observation.hpp"

using sensor_models::scanToPoints;

constexpr double PI = 3.14159265358979323846;

TEST(LidarObservation, CardinalDirections)
{
  auto points = scanToPoints(
    {1.0f, 1.0f, 1.0f, 1.0f},
    0.0, PI / 2.0, 0.12, 3.5);

  ASSERT_EQ(points.size(), 4u);

  EXPECT_NEAR(points[0].x, 1.0, 1e-6);
  EXPECT_NEAR(points[0].y, 0.0, 1e-6);

  EXPECT_NEAR(points[1].x, 0.0, 1e-6);
  EXPECT_NEAR(points[1].y, 1.0, 1e-6);

  EXPECT_NEAR(points[2].x, -1.0, 1e-6);
  EXPECT_NEAR(points[2].y, 0.0, 1e-6);

  EXPECT_NEAR(points[3].x, 0.0, 1e-6);
  EXPECT_NEAR(points[3].y, -1.0, 1e-6);
}

TEST(LidarObservation, RejectInvalidRanges)
{
  const float inf = std::numeric_limits<float>::infinity();
  const float nan = std::numeric_limits<float>::quiet_NaN();

  auto points = scanToPoints(
    {0.05f, inf, -inf, nan, 4.0f, 1.0f},
    0.0, 0.1, 0.12, 3.5);

  ASSERT_EQ(points.size(), 1u);
  EXPECT_EQ(points[0].beam_index, 5u);
  EXPECT_NEAR(points[0].angle, 0.5, 1e-6);
}

TEST(LidarObservation, RangeBoundaries)
{
  const float minimum = 0.12f;
  const float maximum = 3.5f;

  auto points = scanToPoints(
    {minimum, maximum},
    0.0, 0.1, minimum, maximum);

  EXPECT_EQ(points.size(), 2u);
}

TEST(LidarObservation, EmptyScan)
{
  auto points = scanToPoints(
    {}, 0.0, 0.1, 0.12, 3.5);

  EXPECT_TRUE(points.empty());
}
