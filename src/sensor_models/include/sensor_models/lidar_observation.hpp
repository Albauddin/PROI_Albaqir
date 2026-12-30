#pragma once

#include <cmath>
#include <cstddef>
#include <vector>

namespace sensor_models
{

struct LidarPoint
{
  double x;
  double y;
  double range;
  double angle;
  std::size_t beam_index;
};

inline std::vector<LidarPoint> scanToPoints(
  const std::vector<float> & ranges,
  double angle_min,
  double angle_increment,
  double range_min,
  double range_max)
{
  std::vector<LidarPoint> points;
  points.reserve(ranges.size());

  for (std::size_t i = 0; i < ranges.size(); ++i) {
    const double range = ranges[i];

    if (!std::isfinite(range) ||
      range < range_min ||
      range > range_max)
    {
      continue;
    }

    const double angle =
      angle_min + i * angle_increment;

    points.push_back(
      {
        range * std::cos(angle),
        range * std::sin(angle),
        range,
        angle,
        i
      });
  }

  return points;
}


using LidarCluster = std::vector<LidarPoint>;

inline std::vector<LidarCluster> segmentPoints(
  const std::vector<LidarPoint>& points,
  double max_gap)
{
  std::vector<LidarCluster> clusters;

  if (points.empty())
  {
    return clusters;
  }

  clusters.push_back({points.front()});

  for (std::size_t i = 1; i < points.size(); ++i)
  {
    const auto& previous = points[i - 1];
    const auto& current = points[i];

    const double distance = std::hypot(
      current.x - previous.x,
      current.y - previous.y);

    const bool beam_gap =
      current.beam_index != previous.beam_index + 1;

    if (distance > max_gap || beam_gap)
    {
      clusters.emplace_back();
    }

    clusters.back().push_back(current);
  }

  return clusters;
}

}  // namespace sensor_models
