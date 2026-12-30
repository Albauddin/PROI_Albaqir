#pragma once

#include <cmath>
#include <vector>
#include <limits>
#include <Eigen/Dense>

#include "sensor_models/occupancy_map.hpp"

namespace sensor_models
{

struct IcpPose
{
  double x;
  double y;
  double theta;
};

struct IcpCorrespondence
{
  Point2D source;
  Point2D target;
  double squared_distance;
};

inline Point2D transformPoint(
  const Point2D& point,
  const IcpPose& pose)
{
  const double c = std::cos(pose.theta);
  const double s = std::sin(pose.theta);

  return {
    c * point.x - s * point.y + pose.x,
    s * point.x + c * point.y + pose.y
  };
}

inline std::vector<IcpCorrespondence> findCorrespondences(
  const std::vector<Point2D>& source,
  const std::vector<Point2D>& target,
  const IcpPose& initial_pose,
  double max_distance)
{
  std::vector<IcpCorrespondence> correspondences;

  const double max_squared = max_distance * max_distance;

  for (const auto& point : source)
  {
    const auto transformed = transformPoint(
      point, initial_pose);

    double best_squared = max_squared;
    const Point2D* nearest = nullptr;

    for (const auto& reference : target)
    {
      const double dx = transformed.x - reference.x;
      const double dy = transformed.y - reference.y;

      const double squared_distance = dx * dx + dy * dy;

      if (squared_distance <= best_squared)
      {
        best_squared = squared_distance;
        nearest = &reference;
      }
    }

    if (nearest != nullptr)
    {
      correspondences.push_back({
        transformed,
        *nearest,
        best_squared
      });
    }
  }

  return correspondences;
}


inline bool estimateRigidTransform(
  const std::vector<IcpCorrespondence>& matches,
  IcpPose& correction)
{
  if (matches.size() < 3)
  {
    return false;
  }

  Eigen::Vector2d source_center = Eigen::Vector2d::Zero();
  Eigen::Vector2d target_center = Eigen::Vector2d::Zero();

  // Calculate centroids.
  for (const auto& match : matches)
  {
    source_center += Eigen::Vector2d(
      match.source.x, match.source.y);

    target_center += Eigen::Vector2d(
      match.target.x, match.target.y);
  }

  source_center /= static_cast<double>(matches.size());
  target_center /= static_cast<double>(matches.size());

  // Calculate cross-covariance matrix.
  Eigen::Matrix2d H = Eigen::Matrix2d::Zero();

  for (const auto& match : matches)
  {
    Eigen::Vector2d p(match.source.x, match.source.y);
    Eigen::Vector2d q(match.target.x, match.target.y);

    H += (p - source_center) *
         (q - target_center).transpose();
  }

  if (!H.allFinite() || H.norm() < 1e-12)
  {
    return false;
  }

  // Singular value decomposition.
  Eigen::JacobiSVD<Eigen::Matrix2d> svd(
    H, Eigen::ComputeFullU | Eigen::ComputeFullV);

  const Eigen::Matrix2d U = svd.matrixU();
  const Eigen::Matrix2d V = svd.matrixV();

  // Prevent reflections.
  Eigen::Matrix2d D = Eigen::Matrix2d::Identity();

  if ((V * U.transpose()).determinant() < 0.0)
  {
    D(1, 1) = -1.0;
  }

  // Optimal rotation and translation.
  const Eigen::Matrix2d R = V * D * U.transpose();

  const Eigen::Vector2d t =
    target_center - R * source_center;

  correction.x = t.x();
  correction.y = t.y();
  correction.theta = std::atan2(R(1, 0), R(0, 0));

  return true;
}


struct IcpResult
{
  IcpPose pose;
  std::size_t iterations;
  std::size_t correspondences;
  double rmse;
  bool converged;
};

inline IcpPose composePoses(
  const IcpPose& correction,
  const IcpPose& current)
{
  const auto position = transformPoint(
    {current.x, current.y}, correction);

  const double theta =
    correction.theta + current.theta;

  return {
    position.x,
    position.y,
    std::atan2(std::sin(theta), std::cos(theta))
  };
}

inline IcpResult runIcp(
  const std::vector<Point2D>& source,
  const std::vector<Point2D>& target,
  const IcpPose& initial_pose,
  double max_distance = 0.3,
  std::size_t max_iterations = 30,
  double translation_tolerance = 0.0001,
  double rotation_tolerance = 0.0001,
  std::size_t min_matches = 3)
{
  IcpResult result{
    initial_pose,
    0,
    0,
    std::numeric_limits<double>::infinity(),
    false
  };

  for (std::size_t i = 0; i < max_iterations; ++i)
  {
    const auto matches = findCorrespondences(
      source, target, result.pose, max_distance);

    if (matches.size() < min_matches)
    {
      break;
    }

    IcpPose correction{};

    if (!estimateRigidTransform(matches, correction))
    {
      break;
    }

    result.pose = composePoses(
      correction, result.pose);

    result.iterations = i + 1;

    const double translation_change = std::hypot(
      correction.x, correction.y);

    const double rotation_change =
      std::abs(correction.theta);

    if (translation_change < translation_tolerance &&
      rotation_change < rotation_tolerance)
    {
      result.converged = true;
      break;
    }
  }

  // Evaluate the final alignment.
  const auto final_matches = findCorrespondences(
    source, target, result.pose, max_distance);

  result.correspondences = final_matches.size();

  if (!final_matches.empty())
  {
    double squared_error = 0.0;

    for (const auto& match : final_matches)
    {
      squared_error += match.squared_distance;
    }

    result.rmse = std::sqrt(
      squared_error / final_matches.size());
  }

  if (result.correspondences < min_matches)
  {
    result.converged = false;
  }

  return result;
}

}  // namespace sensor_models
