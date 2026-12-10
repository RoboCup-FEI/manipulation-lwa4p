#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>

#include "fakes.hpp"
#include "manipulation_skill_server/gripper_settings.hpp"

namespace manipulation_skill_server::test
{
namespace
{

constexpr double NAN_VALUE = std::numeric_limits<double>::quiet_NaN();

TEST(GripperSettingsTest, RejectsInconsistentValues)
{
  EXPECT_NO_THROW(wsg_settings());
  EXPECT_THROW(GripperSettings(0.08, 0.09, {5.0, 80.0}, 35.0, 0.002), std::invalid_argument);
  EXPECT_THROW(GripperSettings(0.09, 0.0, {5.0, 80.0}, 35.0, 0.002), std::invalid_argument);
  EXPECT_THROW(GripperSettings(0.09, 0.08, {0.0, 80.0}, 35.0, 0.002), std::invalid_argument);
  EXPECT_THROW(GripperSettings(0.09, 0.08, {5.0, 80.0}, 90.0, 0.002), std::invalid_argument);
  EXPECT_THROW(GripperSettings(0.09, 0.08, {5.0, 80.0}, 4.0, 0.002), std::invalid_argument);
  EXPECT_THROW(GripperSettings(0.09, 0.08, {5.0, 80.0}, 35.0, -0.001), std::invalid_argument);
  EXPECT_THROW(GripperSettings(0.09, 0.08, {5.0, 80.0}, 35.0, 0.08), std::invalid_argument);
  EXPECT_THROW(GripperSettings(NAN_VALUE, 0.08, {5.0, 80.0}, 35.0, 0.002), std::invalid_argument);
}

TEST(GapTextTest, WritesMillimetres)
{
  EXPECT_EQ(gap_text(0.0125), "12.5 mm");
  EXPECT_EQ(gap_text(0.0), "0.0 mm");
}

}  // namespace
}  // namespace manipulation_skill_server::test
