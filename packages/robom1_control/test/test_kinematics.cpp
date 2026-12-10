#include <gtest/gtest.h>
#include "robom1_control/kinematics.hpp"
using namespace robom1_control;

TEST(Swerve, ReconstructsVelocityAtEveryWheel)
{
  for (double x : {-0.26, 0.26}) {
    for (double y : {-0.24, 0.24}) {
      for (double previous : {-3.0, 0.0, 2.0}) {
        auto w = inverse(0.7, -0.4, 0.8, x, y, 0.09, previous);
        EXPECT_NEAR(0.09 * w.velocity * std::cos(w.steering), 0.7 - 0.8 * y, 1e-10);
        EXPECT_NEAR(0.09 * w.velocity * std::sin(w.steering), -0.4 + 0.8 * x, 1e-10);
        EXPECT_LE(std::abs(w.steering - previous), pi / 2 + 1e-10);
      }
    }
  }
}
TEST(Swerve, StopRetainsSteeringAndReverseAvoidsHalfTurn)
{
  EXPECT_DOUBLE_EQ(inverse(0, 0, 0, 0.26, 0.24, 0.09, 0.7).steering, 0.7);
  auto w = inverse(-1, 0, 0, 0.26, 0.24, 0.1, 0);
  EXPECT_NEAR(w.steering, 0, 1e-10);
  EXPECT_NEAR(w.velocity, -10, 1e-10);
}
TEST(Odometry, BodyTranslationAndCircularMotion)
{
  double x = 0, y = 0, yaw = pi / 2;
  integrate(x, y, yaw, 1, 0, 0, 1);
  EXPECT_NEAR(x, 0, 1e-10); EXPECT_NEAR(y, 1, 1e-10);
  x = y = yaw = 0;
  integrate(x, y, yaw, 1, 0, 1, pi / 2);
  EXPECT_NEAR(x, 1, 1e-10); EXPECT_NEAR(y, 1, 1e-10);
}

TEST(Omni, TranslationRotationAndCombinedMotionRoundTrip)
{
  for (double vx : {-0.6, 0.0, 0.6}) {
    for (double vy : {-0.4, 0.0, 0.4}) {
      for (double wz : {-1.0, 0.0, 1.0}) {
        const auto wheels = omni_inverse(vx, vy, wz, .52, .48, .05);
        const auto body = omni_forward(wheels, .52, .48, .05);
        EXPECT_NEAR(body[0], vx, 1e-12);
        EXPECT_NEAR(body[1], vy, 1e-12);
        EXPECT_NEAR(body[2], wz, 1e-12);
      }
    }
  }
}
TEST(Omni, WheelSignsAndRadius)
{
  auto w = omni_inverse(1, 0, 0, .52, .48, .05);
  EXPECT_LT(w[0], 0); EXPECT_GT(w[1], 0);
  EXPECT_LT(w[2], 0); EXPECT_GT(w[3], 0);
  EXPECT_NEAR(w[1], std::sqrt(.5)/.05, 1e-12);
  w = omni_inverse(0, 1, 0, .52, .48, .05);
  EXPECT_GT(w[0], 0); EXPECT_GT(w[1], 0);
  EXPECT_LT(w[2], 0); EXPECT_LT(w[3], 0);
  w = omni_inverse(0, 0, 1, .52, .48, .05);
  for (double value : w) {EXPECT_GT(value, 0);}
}
TEST(Omni, WheelLimitPreservesBodyDirection)
{
  auto w = omni_inverse(2, -1, 2, .52, .48, .05);
  const double factor = omni_scale(w, 10);
  EXPECT_LT(factor, 1);
  for (auto & value : w) {value *= factor; EXPECT_LE(std::abs(value), 10+1e-12);}
  const auto body = omni_forward(w, .52, .48, .05);
  EXPECT_NEAR(body[0], 2*factor, 1e-12);
  EXPECT_NEAR(body[1], -factor, 1e-12);
  EXPECT_NEAR(body[2], 2*factor, 1e-12);
  EXPECT_DOUBLE_EQ(omni_scale(omni_inverse(0, 0, 0, .52, .48, .05), 10), 1);
}
