#include <gtest/gtest.h>
#include <cmath>

#include "sensor_models/wheel_odometry.hpp"

using sensor_models::WheelOdometry;

constexpr double RADIUS = 0.033;
constexpr double SEPARATION = 0.160;
constexpr double TOL = 1e-9;
constexpr double PI = 3.141592653589793;

// Test 1: Stationary robot
TEST(WheelOdometryTest, Stationary)
{
    WheelOdometry odom(RADIUS, SEPARATION);

    odom.update(0.0, 0.0);

    EXPECT_NEAR(odom.getX(), 0.0, TOL);
    EXPECT_NEAR(odom.getY(), 0.0, TOL);
    EXPECT_NEAR(odom.getTheta(), 0.0, TOL);
}

// Test 2: Straight forward motion
TEST(WheelOdometryTest, Forward)
{
    WheelOdometry odom(RADIUS, SEPARATION);

    odom.update(1.0, 1.0);

    EXPECT_NEAR(odom.getX(), 0.033, TOL);
    EXPECT_NEAR(odom.getY(), 0.0, TOL);
    EXPECT_NEAR(odom.getTheta(), 0.0, TOL);
}

// Test 3: Straight backward motion
TEST(WheelOdometryTest, Backward)
{
    WheelOdometry odom(RADIUS, SEPARATION);

    odom.update(-1.0, -1.0);

    EXPECT_NEAR(odom.getX(), -0.033, TOL);
    EXPECT_NEAR(odom.getY(), 0.0, TOL);
    EXPECT_NEAR(odom.getTheta(), 0.0, TOL);
}

// Test 4: Counterclockwise rotation
TEST(WheelOdometryTest, Counterclockwise)
{
    WheelOdometry odom(RADIUS, SEPARATION);

    odom.update(-1.0, 1.0);

    EXPECT_NEAR(odom.getX(), 0.0, TOL);
    EXPECT_NEAR(odom.getY(), 0.0, TOL);
    EXPECT_NEAR(odom.getTheta(), 0.4125, TOL);
}

// Test 5: Clockwise rotation
TEST(WheelOdometryTest, Clockwise)
{
    WheelOdometry odom(RADIUS, SEPARATION);

    odom.update(1.0, -1.0);

    EXPECT_NEAR(odom.getX(), 0.0, TOL);
    EXPECT_NEAR(odom.getY(), 0.0, TOL);
    EXPECT_NEAR(odom.getTheta(), -0.4125, TOL);
}

// Test 6: Curved motion using midpoint integration
TEST(WheelOdometryTest, CurvedMotion)
{
    WheelOdometry odom(RADIUS, SEPARATION);

    odom.update(1.0, 2.0);

    EXPECT_NEAR(odom.getX(), 0.0495 * std::cos(0.103125), TOL);
    EXPECT_NEAR(odom.getY(), 0.0495 * std::sin(0.103125), TOL);
    EXPECT_NEAR(odom.getTheta(), 0.20625, TOL);
}

// Test 7: Reset robot pose
TEST(WheelOdometryTest, Reset)
{
    WheelOdometry odom(RADIUS, SEPARATION);

    odom.update(2.0, 3.0);
    odom.reset();

    EXPECT_NEAR(odom.getX(), 0.0, TOL);
    EXPECT_NEAR(odom.getY(), 0.0, TOL);
    EXPECT_NEAR(odom.getTheta(), 0.0, TOL);
}

// Test 8: Angle normalization
TEST(WheelOdometryTest, AngleNormalization)
{
    WheelOdometry odom(RADIUS, SEPARATION);

    odom.update(-10.0, 10.0);

    EXPECT_NEAR(odom.getTheta(), 4.125 - 2.0 * PI, TOL);
}

// Test 9: Multiple consecutive movements
TEST(WheelOdometryTest, AccumulatedMotion)
{
    WheelOdometry odom(RADIUS, SEPARATION);

    for (int i = 0; i < 10; ++i) {
        odom.update(1.0, 1.0);
    }

    EXPECT_NEAR(odom.getX(), 0.33, TOL);
    EXPECT_NEAR(odom.getY(), 0.0, TOL);
    EXPECT_NEAR(odom.getTheta(), 0.0, TOL);
}

// Test 10: Movement after a 90-degree rotation
TEST(WheelOdometryTest, RotatedForwardMotion)
{
    WheelOdometry odom(RADIUS, SEPARATION);

    odom.reset(0.0, 0.0, PI / 2.0);
    odom.update(1.0, 1.0);

    EXPECT_NEAR(odom.getX(), 0.0, TOL);
    EXPECT_NEAR(odom.getY(), 0.033, TOL);
    EXPECT_NEAR(odom.getTheta(), PI / 2.0, TOL);
}

// Test 11: Invalid physical parameters
TEST(WheelOdometryTest, InvalidParameters)
{
    EXPECT_THROW(
        WheelOdometry(0.0, SEPARATION),
        std::invalid_argument);

    EXPECT_THROW(
        WheelOdometry(RADIUS, -0.1),
        std::invalid_argument);
}