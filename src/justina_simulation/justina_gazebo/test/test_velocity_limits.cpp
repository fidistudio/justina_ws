#include <gtest/gtest.h>

#include "justina_gazebo/velocity_limits.hpp"

using justina_gazebo::VelocityLimits;

constexpr VelocityLimits kLimits{0.02, 3.0};

TEST(VelocityLimits, ZeroStaysZero)
{
  EXPECT_DOUBLE_EQ(kLimits.apply(0.0), 0.0);
}

TEST(VelocityLimits, SaturatesKeepingTheSign)
{
  EXPECT_DOUBLE_EQ(kLimits.apply(5.0), 3.0);
  EXPECT_DOUBLE_EQ(kLimits.apply(-5.0), -3.0);
}

TEST(VelocityLimits, RaisesTinyCommandsToTheMinimum)
{
  EXPECT_DOUBLE_EQ(kLimits.apply(0.001), 0.02);
  EXPECT_DOUBLE_EQ(kLimits.apply(-0.001), -0.02);
}

TEST(VelocityLimits, LeavesValuesInRangeUntouched)
{
  EXPECT_DOUBLE_EQ(kLimits.apply(0.5), 0.5);
}
