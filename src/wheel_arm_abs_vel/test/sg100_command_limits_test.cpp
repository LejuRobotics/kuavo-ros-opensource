#include "wheel_arm_abs_vel/sg100/SG100CommandLimits.h"

#include <gtest/gtest.h>
#include <ros/package.h>

using HighlyDynamic::SG100CommandLimits;
using HighlyDynamic::SG100JointLimits;

TEST(SG100CommandLimits, UsesTestUrdfBoundsForEachHand) {
  const auto path = ros::package::getPath("kuavo_assets") + "/models/biped_s400062/urdf/biped_s400062.urdf";
  for (const char* prefix : {"l_", "r_"}) {
    SG100JointLimits native;
    SG100CommandLimits limits;
    ASSERT_TRUE(native.load(path, prefix));
    ASSERT_TRUE(limits.loadUrdf(path, prefix));
    std::vector<float> lower(SG100JointLimits::kDof, -100.0f);
    std::vector<float> upper(SG100JointLimits::kDof, 100.0f);
    limits.clamp(lower);
    limits.clamp(upper);
    for (std::size_t i = 0; i < lower.size(); ++i) {
      EXPECT_FLOAT_EQ(lower[i], static_cast<float>(native.lower()[i]));
      EXPECT_FLOAT_EQ(upper[i], static_cast<float>(native.upper()[i]));
    }
  }
}

TEST(SG100CommandLimits, ConvertsLegacyCommandAnglesAndRejectsAnInvalidReload) {
  const auto dir = ros::package::getPath("hardware_node") + "/config/sg100/";
  for (const auto* hand : {"left", "right"}) {
    SG100CommandLimits limits;
    ASSERT_TRUE(limits.loadJson(dir + hand + "/joint_angle_map.json"));
    constexpr double rad = 3.14159265358979323846 / 180.0;
    std::vector<float> positions(SG100JointLimits::kDof, 0.0f);
    positions[1] = -100.0f;
    positions[3] = 100.0f;
    positions[8] = 100.0f;
    limits.clamp(positions);
    EXPECT_FLOAT_EQ(positions[1], static_cast<float>(-135.0 * rad));
    EXPECT_FLOAT_EQ(positions[3], 0.0f);
    EXPECT_FLOAT_EQ(positions[8], static_cast<float>(180.0 * rad));
    ASSERT_FALSE(limits.loadJson("/dev/null"));
    EXPECT_THROW(limits.clamp(positions), std::bad_optional_access);
  }
}
