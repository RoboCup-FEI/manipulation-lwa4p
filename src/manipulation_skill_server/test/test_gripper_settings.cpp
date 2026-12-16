#include <gtest/gtest.h>

#include <functional>
#include <limits>
#include <stdexcept>

#include "fakes.hpp"
#include "manipulation_skill_server/gripper_settings.hpp"

namespace manipulation_skill_server::test
{
namespace
{

constexpr double NAN_VALUE = std::numeric_limits<double>::quiet_NaN();

/// Expects `validate()` to throw for the WSG settings with one change.
void expect_invalid(const std::function<void(GripperSettings &)> & change)
{
  GripperSettings settings = wsg_settings();
  change(settings);
  EXPECT_THROW(settings.validate(), std::invalid_argument);
}

TEST(GripperSettingsTest, RejectsInconsistentValues)
{
  EXPECT_NO_THROW(wsg_settings().validate());
  expect_invalid([](GripperSettings & s) {s.open_gap_m = 0.09;});
  expect_invalid([](GripperSettings & s) {s.open_gap_m = 0.0;});
  expect_invalid([](GripperSettings & s) {s.min_force_n = 0.0;});
  expect_invalid([](GripperSettings & s) {s.default_force_n = 90.0;});
  expect_invalid([](GripperSettings & s) {s.default_force_n = 4.0;});
  expect_invalid([](GripperSettings & s) {s.gap_tolerance_m = -0.001;});
  expect_invalid([](GripperSettings & s) {s.gap_tolerance_m = 0.085;});
  expect_invalid([](GripperSettings & s) {s.max_gap_m = NAN_VALUE;});
}

TEST(GapTextTest, WritesMillimetres)
{
  EXPECT_EQ(gap_text(0.0125), "12.5 mm");
  EXPECT_EQ(gap_text(0.0), "0.0 mm");
}

}  // namespace
}  // namespace manipulation_skill_server::test
