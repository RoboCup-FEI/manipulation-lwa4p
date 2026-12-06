#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "grasp_point_cv/grasp_point_cv.hpp"

using grasp_point_cv::CameraIntrinsics;
using grasp_point_cv::HoughParams;

// Tests of the pure logic: no ROS, no camera, synthetic images only.

TEST(ValidateSettings, DefaultsAreValid)
{
  EXPECT_EQ(grasp_point_cv::validate_settings(HoughParams{}, 5), "");
}

TEST(ValidateSettings, RejectsEvenOrNonPositiveBlurKernel)
{
  HoughParams hough;
  hough.blur_kernel = 4;  // GaussianBlur would throw
  EXPECT_NE(grasp_point_cv::validate_settings(hough, 5), "");
  hough.blur_kernel = 0;
  EXPECT_NE(grasp_point_cv::validate_settings(hough, 5), "");
}

TEST(ValidateSettings, RejectsEvenOrNonPositiveDepthWindow)
{
  EXPECT_NE(grasp_point_cv::validate_settings(HoughParams{}, 4), "");  // score > 1
  EXPECT_NE(grasp_point_cv::validate_settings(HoughParams{}, 0), "");  // division by zero
  EXPECT_NE(grasp_point_cv::validate_settings(HoughParams{}, -3), "");
}

TEST(ValidateSettings, RejectsBadHoughValues)
{
  HoughParams hough;
  hough.dp = 0.0;
  EXPECT_NE(grasp_point_cv::validate_settings(hough, 5), "");

  hough = HoughParams{};
  hough.min_radius = 70;  // > max_radius = 60
  EXPECT_NE(grasp_point_cv::validate_settings(hough, 5), "");

  hough = HoughParams{};
  hough.accumulator_threshold = 0.0;
  EXPECT_NE(grasp_point_cv::validate_settings(hough, 5), "");
}

TEST(MedianDepth, SkipsZerosAndConvertsToMetres)
{
  cv::Mat depth_mm(10, 10, CV_16UC1, cv::Scalar(0));
  depth_mm.at<std::uint16_t>(5, 5) = 400;
  depth_mm.at<std::uint16_t>(5, 6) = 500;
  depth_mm.at<std::uint16_t>(6, 5) = 600;

  const grasp_point_cv::DepthSample sample = grasp_point_cv::median_depth(depth_mm, 5, 5, 3);
  EXPECT_EQ(sample.valid_pixels, 3);
  EXPECT_DOUBLE_EQ(sample.depth_m, 0.5);
}

TEST(MedianDepth, WindowAtTheImageBorder)
{
  const cv::Mat depth_mm(10, 10, CV_16UC1, cv::Scalar(1000));
  // 5x5 window around the corner: only the 3x3 part inside the image counts.
  const grasp_point_cv::DepthSample sample = grasp_point_cv::median_depth(depth_mm, 0, 0, 5);
  EXPECT_EQ(sample.valid_pixels, 9);
  EXPECT_DOUBLE_EQ(sample.depth_m, 1.0);
}

TEST(BackProject, PrincipalPointIsOnTheOpticalAxis)
{
  const CameraIntrinsics camera{600.0, 600.0, 320.0, 240.0};
  const cv::Point3d centre = grasp_point_cv::back_project(320.0, 240.0, 0.5, camera);
  EXPECT_DOUBLE_EQ(centre.x, 0.0);
  EXPECT_DOUBLE_EQ(centre.y, 0.0);
  EXPECT_DOUBLE_EQ(centre.z, 0.5);

  // 60 px right of the centre at 0.5 m with fx = 600: x = 60 * 0.5 / 600 = 0.05 m.
  const cv::Point3d right = grasp_point_cv::back_project(380.0, 240.0, 0.5, camera);
  EXPECT_DOUBLE_EQ(right.x, 0.05);
}

TEST(FindCandidates, OneCircleWithFullDepthHasScoreOne)
{
  cv::Mat bgr(480, 640, CV_8UC3, cv::Scalar(255, 255, 255));
  // LINE_AA: smooth edges, as on a real image; Hough misses a hard-edged synthetic circle.
  cv::circle(bgr, cv::Point(400, 300), 40, cv::Scalar(0, 0, 0), cv::FILLED, cv::LINE_AA);
  const cv::Mat depth_mm(480, 640, CV_16UC1, cv::Scalar(500));
  const CameraIntrinsics camera{615.0, 615.0, 320.0, 240.0};

  const std::vector<grasp_point_cv::Candidate> candidates =
    grasp_point_cv::find_candidates(bgr, depth_mm, camera, HoughParams{}, 5, 0.0);

  ASSERT_EQ(candidates.size(), 1u);
  EXPECT_FLOAT_EQ(candidates[0].score, 1.0f);
  EXPECT_EQ(candidates[0].valid_pixels, 25);
  EXPECT_DOUBLE_EQ(candidates[0].position.z, 0.5);
  EXPECT_NEAR(candidates[0].position.x, (400.0 - 320.0) * 0.5 / 615.0, 1e-3);
}

TEST(FindCandidates, NoDepthNoCandidate)
{
  cv::Mat bgr(480, 640, CV_8UC3, cv::Scalar(255, 255, 255));
  cv::circle(bgr, cv::Point(400, 300), 40, cv::Scalar(0, 0, 0), cv::FILLED, cv::LINE_AA);
  const cv::Mat depth_mm(480, 640, CV_16UC1, cv::Scalar(0));  // camera saw nothing
  const CameraIntrinsics camera{615.0, 615.0, 320.0, 240.0};

  EXPECT_TRUE(
    grasp_point_cv::find_candidates(bgr, depth_mm, camera, HoughParams{}, 5, 0.0).empty());
  // fixed_z replaces the missing depth.
  EXPECT_EQ(
    grasp_point_cv::find_candidates(bgr, depth_mm, camera, HoughParams{}, 5, 0.3).size(), 1u);
}
