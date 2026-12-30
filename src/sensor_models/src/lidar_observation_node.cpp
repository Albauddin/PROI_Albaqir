#include <chrono>
#include <cmath>
#include <memory>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/srv/get_map.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include "sensor_models/lidar_observation.hpp"
#include "sensor_models/occupancy_map.hpp"
#include "sensor_models/icp_2d.hpp"

#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"

class LidarObservationNode : public rclcpp::Node
{
public:
  LidarObservationNode()
  : Node("lidar_observation_node"),
    tf_buffer_(get_clock()),
    tf_listener_(tf_buffer_)
  {
    initial_pose_.x = declare_parameter("initial_x", 0.0);
    initial_pose_.y = declare_parameter("initial_y", 0.0);
    initial_pose_.theta = declare_parameter("initial_yaw", 0.0);

    map_surface_only_ =
      declare_parameter("map_surface_only", false);

    icp_max_iterations_ =
      declare_parameter<int>("icp_max_iterations", 30);

    icp_translation_tolerance_ =
      declare_parameter("icp_translation_tolerance", 0.001);

    icp_rotation_tolerance_ =
      declare_parameter("icp_rotation_tolerance", 0.001);

    scan_sub_ =
      create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan",
      rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
      {
        processScan(msg);
      });

    map_sub_ =
      create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/map",
      rclcpp::QoS(1).reliable().transient_local(),
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg)
      {
        processMap(msg);
      });

    wheel_sub_ =
        create_subscription<nav_msgs::msg::Odometry>(
        "/wheel/odom",
        rclcpp::SensorDataQoS(),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr msg)
        {
            processWheelOdometry(msg);
        });

    // Give evaluators the exact reference used by the wheel prediction.
    origin_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
      "/lidar/wheel_origin", rclcpp::QoS(1).transient_local());

    pose_pub_ =
        create_publisher<geometry_msgs::msg::PoseStamped>(
        "/lidar/icp_pose", 10);

    map_client_ = create_client<nav_msgs::srv::GetMap>(
      "/map_server/map");

    map_timer_ = create_wall_timer(
      std::chrono::seconds(1),
      [this]()
      {
        requestMap();
      });
  }

private:
  template<typename Quaternion>
  static double getYaw(const Quaternion& q)
  {
    return std::atan2(
      2.0 * (q.w * q.z + q.x * q.y),
      1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  }

  void requestMap()
  {
    if (!map_points_.empty() ||
      map_request_pending_ ||
      !map_client_->service_is_ready())
    {
      return;
    }

    map_request_pending_ = true;

    RCLCPP_INFO(get_logger(), "Requesting map from map server");

    auto request =
      std::make_shared<nav_msgs::srv::GetMap::Request>();

    map_client_->async_send_request(
      request,
      [this](rclcpp::Client<nav_msgs::srv::GetMap>::SharedFuture future)
      {
        map_request_pending_ = false;

        if (map_points_.empty())
        {
          processMap(
            std::make_shared<nav_msgs::msg::OccupancyGrid>(
              future.get()->map));
        }
      });
  }

  void processMap(
    nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg)
  {
    const auto& origin = msg->info.origin;

    map_points_ = sensor_models::occupancyToPoints(
      msg->data,
      msg->info.width,
      msg->info.height,
      msg->info.resolution,
      origin.position.x,
      origin.position.y,
      getYaw(origin.orientation),
      65,
      map_surface_only_);

    RCLCPP_INFO(
      get_logger(),
      "Map received: %u x %u | Reference points: %zu",
      msg->info.width,
      msg->info.height,
      map_points_.size());
  }

  void processScan(
  sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
{
  if (scans_received_ > 0 && scans_received_ % 50 == 0)
    {
      RCLCPP_INFO(
        get_logger(),
        "Diagnostics: Received=%zu | Map wait=%zu | "
        "Wheel wait=%zu | Timestamp rejected=%zu | "
        "TF failed=%zu | ICP failed=%zu | Published=%zu",
        scans_received_,
        map_wait_,
        wheel_wait_,
        timestamp_rejected_,
        tf_failed_,
        icp_failed_,
        poses_published_);
    }

    ++scans_received_;

    if (map_points_.empty())
    {
      ++map_wait_;
      return;
    }

    if (!wheel_ready_)
    {
      ++wheel_wait_;
      return;
    }

  // Check timestamp synchronization.
  const rclcpp::Time scan_stamp(msg->header.stamp);

  if (std::abs((scan_stamp - wheel_stamp_).seconds()) > 0.1)
    {
      ++timestamp_rejected_;
      return;
    }

  // Convert LiDAR measurements to Cartesian points.
  const auto points = sensor_models::scanToPoints(
    msg->ranges,
    msg->angle_min,
    msg->angle_increment,
    msg->range_min,
    msg->range_max);

  // Obtain the LiDAR mounting transformation.
  sensor_models::IcpPose sensor_offset{};

  try
  {
    const auto transform = tf_buffer_.lookupTransform(
      "base_footprint",
      msg->header.frame_id,
      tf2::TimePointZero);

    sensor_offset.x = transform.transform.translation.x;
    sensor_offset.y = transform.transform.translation.y;
    sensor_offset.theta = getYaw(
      transform.transform.rotation);
  }
  catch (const tf2::TransformException& ex)
    {
      ++tf_failed_;
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "Waiting for sensor transform: %s", ex.what());

    return;
  }

  // Express LiDAR points in the robot frame.
  std::vector<sensor_models::Point2D> source;
  source.reserve(points.size());

  for (const auto& point : points)
  {
    source.push_back(
      sensor_models::transformPoint(
        {point.x, point.y}, sensor_offset));
  }

  // Calculate relative wheel odometry motion.
  const auto relative_motion = sensor_models::composePoses(
    inversePose(wheel_origin_),
    wheel_pose_);

  // Calculate the initial ICP guess in the map frame.
  const auto predicted_pose = sensor_models::composePoses(
    initial_pose_,
    relative_motion);

  const auto start = std::chrono::steady_clock::now();

  // Perform scan-to-map ICP.
  const auto result = sensor_models::runIcp(
      source,
      map_points_,
      predicted_pose,
      0.3,
      static_cast<std::size_t>(icp_max_iterations_),
      icp_translation_tolerance_,
      icp_rotation_tolerance_);

  const double duration_ms =
    std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - start).count();

  // Publish successful ICP estimates.
  if (!result.converged)
    {
      ++icp_failed_;
    }

    if (result.converged)
  {
    geometry_msgs::msg::PoseStamped pose_msg;

    pose_msg.header.stamp = msg->header.stamp;
    pose_msg.header.frame_id = "map";

    pose_msg.pose.position.x = result.pose.x;
    pose_msg.pose.position.y = result.pose.y;

    pose_msg.pose.orientation.z =
      std::sin(result.pose.theta / 2.0);

    pose_msg.pose.orientation.w =
      std::cos(result.pose.theta / 2.0);

    pose_pub_->publish(pose_msg);
      ++poses_published_;
  }

  RCLCPP_INFO_THROTTLE(
    get_logger(), *get_clock(), 2000,
    "ICP: x=%.4f y=%.4f yaw=%.4f | "
    "RMSE=%.4f m | Matches=%zu/%zu | "
    "Iterations=%zu | Converged=%s | Time=%.2f ms",
    result.pose.x,
    result.pose.y,
    result.pose.theta,
    result.rmse,
    result.correspondences,
    source.size(),
    result.iterations,
    result.converged ? "yes" : "no",
    duration_ms);
}

  void processWheelOdometry(
    nav_msgs::msg::Odometry::ConstSharedPtr msg)
    {
    const auto& pose = msg->pose.pose;

    wheel_pose_ = {
        pose.position.x,
        pose.position.y,
        getYaw(pose.orientation)
    };

    wheel_stamp_ = rclcpp::Time(msg->header.stamp);

    // Save the wheel odometry pose when ICP starts.
    if (!wheel_ready_)
    {
        wheel_origin_ = wheel_pose_;
        wheel_ready_ = true;
        geometry_msgs::msg::PoseStamped origin;
        origin.header = msg->header;
        origin.pose = pose;
        origin_pub_->publish(origin);
    }
    }

    sensor_models::IcpPose inversePose(
    const sensor_models::IcpPose& pose)
    {
    const double c = std::cos(pose.theta);
    const double s = std::sin(pose.theta);

    return {
        -c * pose.x - s * pose.y,
        s * pose.x - c * pose.y,
        -pose.theta
    };
    }
  std::size_t scans_received_ = 0;
  std::size_t map_wait_ = 0;
  std::size_t wheel_wait_ = 0;
  std::size_t timestamp_rejected_ = 0;
  std::size_t tf_failed_ = 0;
  std::size_t icp_failed_ = 0;
  std::size_t poses_published_ = 0;

  int icp_max_iterations_ = 30;
  double icp_translation_tolerance_ = 0.001;
  double icp_rotation_tolerance_ = 0.001;

  bool map_request_pending_ = false;

  rclcpp::Client<nav_msgs::srv::GetMap>::SharedPtr map_client_;
  rclcpp::TimerBase::SharedPtr map_timer_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  sensor_models::IcpPose initial_pose_{};

  bool map_surface_only_ = false;

  std::vector<sensor_models::Point2D> map_points_;

  rclcpp::Subscription<
    sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;

  rclcpp::Subscription<
    nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;

  sensor_models::IcpPose wheel_pose_{};
  sensor_models::IcpPose wheel_origin_{};

  bool wheel_ready_ = false;

  rclcpp::Time wheel_stamp_{0, 0, RCL_ROS_TIME};

  rclcpp::Subscription<
    nav_msgs::msg::Odometry>::SharedPtr wheel_sub_;

  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr origin_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  };

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LidarObservationNode>());
  rclcpp::shutdown();
  return 0;
}