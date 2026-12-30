#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace sensor_models
{

struct Point2D
{
  double x;
  double y;
};

inline std::vector<Point2D> occupancyToPoints(
  const std::vector<int8_t>& data,
  std::size_t width,
  std::size_t height,
  double resolution,
  double origin_x,
  double origin_y,
  double origin_yaw,
  int occupied_threshold = 65,
  bool surface_only = false)
{
  std::vector<Point2D> points;

  if (width == 0 || height == 0 ||
    data.size() != width * height ||
    resolution <= 0.0)
  {
    return points;
  }

  const double c = std::cos(origin_yaw);
  const double s = std::sin(origin_yaw);

  for (std::size_t v = 0; v < height; ++v)
  {
    for (std::size_t u = 0; u < width; ++u)
    {
      const std::size_t index = v * width + u;

      if (data[index] < occupied_threshold)
      {
        continue;
      }

      if (surface_only)
      {
        const bool borders_free =
          (u > 0 && data[index - 1] == 0) ||
          (u + 1 < width && data[index + 1] == 0) ||
          (v > 0 && data[index - width] == 0) ||
          (v + 1 < height && data[index + width] == 0);

        if (!borders_free)
        {
          continue;
        }
      }

      const double local_x = (u + 0.5) * resolution;
      const double local_y = (v + 0.5) * resolution;

      points.push_back({
        origin_x + c * local_x - s * local_y,
        origin_y + s * local_x + c * local_y
      });
    }
  }

  return points;
}

}  // namespace sensor_models