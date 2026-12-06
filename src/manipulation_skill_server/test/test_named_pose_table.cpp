#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>

#include "manipulation_skill_server/named_pose_table.hpp"

namespace manipulation_skill_server::test
{
namespace
{

TEST(NamedPoseTable, FindsPoseByName)
{
  const NamedPoseTable table({{"home", {{"arm_joint_1", 0.25}}}});

  const JointTarget * home = table.find("home");

  ASSERT_NE(home, nullptr);
  EXPECT_DOUBLE_EQ(home->at("arm_joint_1"), 0.25);
}

TEST(NamedPoseTable, ReturnsNullForUnknownName)
{
  const NamedPoseTable table({{"home", {{"arm_joint_1", 0.0}}}});

  EXPECT_EQ(table.find("work1"), nullptr);
  EXPECT_EQ(table.find(""), nullptr);
}

TEST(NamedPoseTable, RejectsInvalidPoses)
{
  EXPECT_THROW(NamedPoseTable({{"", {{"arm_joint_1", 0.0}}}}), std::invalid_argument);
  EXPECT_THROW(NamedPoseTable({{"home", {}}}), std::invalid_argument);
  EXPECT_THROW(NamedPoseTable({{"home", {{"", 0.0}}}}), std::invalid_argument);
  EXPECT_THROW(
    NamedPoseTable({{"home", {{"arm_joint_1", std::numeric_limits<double>::quiet_NaN()}}}}),
    std::invalid_argument);
}

}  // namespace
}  // namespace manipulation_skill_server::test
