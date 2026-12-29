#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "nav_msgs/msg/odometry.hpp"

#include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include "sensor_models/wheel_odometry.hpp"

namespace sensor_models
{

class WheelOdometryNode : public rclcpp::Node
{
public:
    WheelOdometryNode()
        : Node("wheel_odometry_node")
    {
        // Robot physical parameters
        wheel_radius_ =
            declare_parameter<double>("wheel_radius", 0.033);

        wheel_separation_ =
            declare_parameter<double>("wheel_separation", 0.160);

        // Wheel joint names
        left_joint_ = declare_parameter<std::string>(
            "left_joint", "wheel_left_joint");

        right_joint_ = declare_parameter<std::string>(
            "right_joint", "wheel_right_joint");

        // Coordinate frames
        odom_frame_ = declare_parameter<std::string>(
            "odom_frame", "wheel_odom");

        base_frame_ = declare_parameter<std::string>(
            "base_frame", "base_footprint");

        // Initialize mathematical model
        odometry_ = std::make_unique<WheelOdometry>(
            wheel_radius_, wheel_separation_);

        // The default mutually exclusive callback group serializes this
        // service with jointCallback. The next valid sample is a baseline.
        reset_service_ = create_service<Trigger>(
            "/wheel/reset_odometry",
            [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
                odometry_->reset();
                initialized_ = false;
                previous_left_ = previous_right_ = 0.0;
                previous_stamp_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
                response->success = true;
                response->message = "Wheel odometry reset";
            });

        // Odometry publisher
        odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(
            "wheel/odom", 10);

        // Joint state subscriber
        joint_sub_ = create_subscription<
            sensor_msgs::msg::JointState>(
            "joint_states",
            rclcpp::SensorDataQoS(),
            std::bind(
                &WheelOdometryNode::jointCallback,
                this,
                std::placeholders::_1));

        RCLCPP_INFO(
            get_logger(),
            "Wheel odometry initialized. Radius: %.3f m, "
            "Separation: %.3f m",
            wheel_radius_,
            wheel_separation_);
    }

private:
    // Robot parameters
    double wheel_radius_;
    double wheel_separation_;

    std::string left_joint_;
    std::string right_joint_;

    std::string odom_frame_;
    std::string base_frame_;

    // Mathematical model
    std::unique_ptr<WheelOdometry> odometry_;

    // Previous measurements
    bool initialized_ = false;

    double previous_left_ = 0.0;
    double previous_right_ = 0.0;

    rclcpp::Time previous_stamp_{0, 0, RCL_ROS_TIME};

    using Trigger = std_srvs::srv::Trigger;
    rclcpp::Service<Trigger>::SharedPtr reset_service_;

    // ROS communication
    rclcpp::Subscription<
        sensor_msgs::msg::JointState>::SharedPtr joint_sub_;

    rclcpp::Publisher<
        nav_msgs::msg::Odometry>::SharedPtr odom_pub_;

    void jointCallback(
        const sensor_msgs::msg::JointState::SharedPtr msg)
    {
        // Find wheel joints by name
        auto left_it = std::find(
            msg->name.begin(), msg->name.end(), left_joint_);

        auto right_it = std::find(
            msg->name.begin(), msg->name.end(), right_joint_);

        if (left_it == msg->name.end() ||
            right_it == msg->name.end())
        {
            RCLCPP_WARN(get_logger(), "Wheel joints missing");
            return;
        }

        // Extract joint indices
        const auto left_idx = static_cast<std::size_t>(
            left_it - msg->name.begin());

        const auto right_idx = static_cast<std::size_t>(
            right_it - msg->name.begin());

        if (left_idx >= msg->position.size() ||
            right_idx >= msg->position.size())
        {
            return;
        }

        // Extract angular positions
        const double current_left = msg->position[left_idx];
        const double current_right = msg->position[right_idx];

        if (!std::isfinite(current_left) ||
            !std::isfinite(current_right))
        {
            return;
        }

        if (msg->header.stamp.sec < 0 || msg->header.stamp.nanosec >= 1000000000U)
        {
            return;
        }

        const rclcpp::Time current_stamp(msg->header.stamp);

        // Initialize or handle simulation time reset
        if (!initialized_ || current_stamp < previous_stamp_)
        {
            odometry_->reset();

            previous_left_ = current_left;
            previous_right_ = current_right;
            previous_stamp_ = current_stamp;

            initialized_ = true;
            return;
        }

        // Calculate elapsed simulation time
        const double dt =
            (current_stamp - previous_stamp_).seconds();

        if (dt <= 0.0)
        {
            return;
        }

        // Calculate angular displacement
        const double delta_left = current_left - previous_left_;
        const double delta_right = current_right - previous_right_;

        // Update robot pose
        odometry_->update(delta_left, delta_right);

        // Calculate linear and angular velocity
        const double linear_velocity =
            wheel_radius_ * (delta_right + delta_left)
            / (2.0 * dt);

        const double angular_velocity =
            wheel_radius_ * (delta_right - delta_left)
            / (wheel_separation_ * dt);

        // Publish odometry
        publishOdometry(
            current_stamp, linear_velocity, angular_velocity);

        // Store measurements for next iteration
        previous_left_ = current_left;
        previous_right_ = current_right;
        previous_stamp_ = current_stamp;
    }

    void publishOdometry(
        const rclcpp::Time & stamp,
        double linear_velocity,
        double angular_velocity)
    {
        nav_msgs::msg::Odometry odom_msg;

        // Measurement timestamp and coordinate frames
        odom_msg.header.stamp = stamp;
        odom_msg.header.frame_id = odom_frame_;
        odom_msg.child_frame_id = base_frame_;

        // Robot position
        odom_msg.pose.pose.position.x = odometry_->getX();
        odom_msg.pose.pose.position.y = odometry_->getY();
        odom_msg.pose.pose.position.z = 0.0;

        // Convert heading angle to quaternion
        tf2::Quaternion quaternion;

        quaternion.setRPY(
            0.0,
            0.0,
            odometry_->getTheta());

        odom_msg.pose.pose.orientation =
            tf2::toMsg(quaternion);

        // Robot velocity
        odom_msg.twist.twist.linear.x = linear_velocity;
        odom_msg.twist.twist.linear.y = 0.0;
        odom_msg.twist.twist.angular.z = angular_velocity;

        // Covariance will be characterized in M1.5.
        // Default zero values are uncalibrated placeholders.

        odom_pub_->publish(odom_msg);
    }
};

}  // namespace sensor_models

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);

    auto node =
        std::make_shared<sensor_models::WheelOdometryNode>();

    rclcpp::spin(node);

    rclcpp::shutdown();

    return 0;
}