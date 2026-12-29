#ifndef SENSOR_MODELS__WHEEL_ODOMETRY_HPP_
#define SENSOR_MODELS__WHEEL_ODOMETRY_HPP_

#include <cmath>
#include <stdexcept>

namespace sensor_models
{

class WheelOdometry
{
public:
    WheelOdometry(double wheel_radius, double wheel_separation)
        : wheel_radius_(wheel_radius),
          wheel_separation_(wheel_separation)
    {
        if (!std::isfinite(wheel_radius_) ||
            !std::isfinite(wheel_separation_) ||
            wheel_radius_ <= 0.0 ||
            wheel_separation_ <= 0.0)
        {
            throw std::invalid_argument(
                "Wheel dimensions must be finite and positive");
        }
    }

    void update(double delta_phi_left, double delta_phi_right)
    {
        if (!std::isfinite(delta_phi_left) ||
            !std::isfinite(delta_phi_right))
        {
            throw std::invalid_argument(
                "Wheel displacements must be finite");
        }

        // Convert angular displacement to linear displacement
        const double delta_s_left =
            wheel_radius_ * delta_phi_left;

        const double delta_s_right =
            wheel_radius_ * delta_phi_right;

        // Differential-drive motion model
        const double delta_s =
            (delta_s_right + delta_s_left) / 2.0;

        const double delta_theta =
            (delta_s_right - delta_s_left) / wheel_separation_;

        // Midpoint integration
        const double theta_mid = theta_ + delta_theta / 2.0;

        x_ += delta_s * std::cos(theta_mid);
        y_ += delta_s * std::sin(theta_mid);

        theta_ = normalizeAngle(theta_ + delta_theta);
    }

    void reset(double x = 0.0,
               double y = 0.0,
               double theta = 0.0)
    {
        x_ = x;
        y_ = y;
        theta_ = normalizeAngle(theta);
    }

    double getX() const { return x_; }
    double getY() const { return y_; }
    double getTheta() const { return theta_; }

private:
    static double normalizeAngle(double angle)
    {
        return std::atan2(std::sin(angle), std::cos(angle));
    }

    const double wheel_radius_;
    const double wheel_separation_;

    double x_ = 0.0;
    double y_ = 0.0;
    double theta_ = 0.0;
};

}  // namespace sensor_models

#endif  // SENSOR_MODELS__WHEEL_ODOMETRY_HPP_