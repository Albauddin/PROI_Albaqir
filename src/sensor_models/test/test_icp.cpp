#include <gtest/gtest.h>
#include <cmath>

#include "sensor_models/icp_2d.hpp"
#include "sensor_models/occupancy_map.hpp"

using namespace sensor_models;

TEST(OccupancyMap, ConvertOccupiedCells)
{
  const auto points = occupancyToPoints(
    {0, 100, -1, 100},
    2, 2, 0.05, 0.0, 0.0, 0.0);

  ASSERT_EQ(points.size(), 2u);

  EXPECT_NEAR(points[0].x, 0.075, 1e-6);
  EXPECT_NEAR(points[0].y, 0.025, 1e-6);

  EXPECT_NEAR(points[1].x, 0.075, 1e-6);
  EXPECT_NEAR(points[1].y, 0.075, 1e-6);
}

TEST(OccupancyMap, RotatedOrigin)
{
  const auto points = occupancyToPoints(
    {100},
    1, 1, 0.1, 1.0, 2.0, 1.57079632679);

  ASSERT_EQ(points.size(), 1u);

  EXPECT_NEAR(points[0].x, 0.95, 1e-6);
  EXPECT_NEAR(points[0].y, 2.05, 1e-6);
}

TEST(ICP, NearestNeighbourAndOutlierRejection)
{
  const std::vector<Point2D> source = {
    {0.0, 0.0},
    {1.0, 0.0},
    {10.0, 10.0}
  };

  const std::vector<Point2D> target = {
    {1.02, 2.0},
    {1.03, 3.0}
  };

  const IcpPose initial = {
    1.0, 2.0, 1.57079632679
  };

  const auto matches = findCorrespondences(
    source, target, initial, 0.2);

  ASSERT_EQ(matches.size(), 2u);

  EXPECT_NEAR(
    std::sqrt(matches[0].squared_distance), 0.02, 1e-6);

  EXPECT_NEAR(
    std::sqrt(matches[1].squared_distance), 0.03, 1e-6);
}

TEST(ICP, RecoverRigidTransformation)
{
  const IcpPose expected = {2.0, -1.0, 0.523598775598};

  const std::vector<Point2D> source = {
    {0.0, 0.0},
    {1.0, 0.0},
    {0.0, 1.0}
  };

  std::vector<IcpCorrespondence> matches;

  for (const auto& point : source)
  {
    matches.push_back({
      point,
      transformPoint(point, expected),
      0.0
    });
  }

  IcpPose result{};

  ASSERT_TRUE(estimateRigidTransform(matches, result));

  EXPECT_NEAR(result.x, expected.x, 1e-6);
  EXPECT_NEAR(result.y, expected.y, 1e-6);
  EXPECT_NEAR(result.theta, expected.theta, 1e-6);
}

TEST(ICP, CompleteAlignment)
{
  const IcpPose expected = {0.5, -0.3, 0.2};
  const IcpPose initial = {0.4, -0.25, 0.15};

  std::vector<Point2D> source = {
    {0.0, 0.0},
    {1.0, 0.0},
    {0.0, 1.0},
    {1.5, 0.7},
    {0.5, 2.0}
  };

  std::vector<Point2D> target;

  for (const auto& point : source)
  {
    target.push_back(transformPoint(point, expected));
  }

  source.push_back({10.0, 10.0});

  const auto result = runIcp(source, target, initial);

  ASSERT_TRUE(result.converged);
  EXPECT_EQ(result.correspondences, 5u);

  EXPECT_NEAR(result.pose.x, expected.x, 1e-6);
  EXPECT_NEAR(result.pose.y, expected.y, 1e-6);
  EXPECT_NEAR(result.pose.theta, expected.theta, 1e-6);
  EXPECT_NEAR(result.rmse, 0.0, 1e-6);
}

TEST(ICP, InsufficientCorrespondences)
{
  const std::vector<Point2D> source = {{0.0, 0.0}};
  const std::vector<Point2D> target = {{10.0, 10.0}};

  const auto result = runIcp(
    source, target, {0.0, 0.0, 0.0});

  EXPECT_FALSE(result.converged);
  EXPECT_EQ(result.correspondences, 0u);
}

TEST(OccupancyMap, BoundaryExtraction)
{
  std::vector<int8_t> grid(25, 0);

  for (std::size_t y = 1; y <= 3; ++y)
  {
    for (std::size_t x = 1; x <= 3; ++x)
    {
      grid[y * 5 + x] = 100;
    }
  }

  const auto all_points = occupancyToPoints(
    grid, 5, 5, 0.01, 0.0, 0.0, 0.0);

  const auto boundary_points = occupancyToPoints(
    grid, 5, 5, 0.01, 0.0, 0.0, 0.0, 65, true);

  EXPECT_EQ(all_points.size(), 9u);
  EXPECT_EQ(boundary_points.size(), 8u);
}
