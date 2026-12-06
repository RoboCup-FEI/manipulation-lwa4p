#pragma once

#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace grasp_point_cv
{

// Pinhole intrinsics from CameraInfo (K), in pixels.
struct CameraIntrinsics
{
  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;
};

// GaussianBlur + HoughCircles settings.
struct HoughParams
{
  int blur_kernel = 5;  // odd
  double dp = 1.0;
  double min_dist_ratio = 1.0 / 16.0;   // of the image height
  double canny_threshold = 100.0;       // param1
  double accumulator_threshold = 60.0;  // param2
  int min_radius = 25;                  // px
  int max_radius = 60;                  // px
};

// Median depth in a window around a pixel.
struct DepthSample
{
  double depth_m = 0.0;  // 0 if no valid pixel
  int valid_pixels = 0;
};

// One grasp candidate in the camera optical frame.
struct Candidate
{
  cv::Point3d position;  // m
  cv::Vec3f circle;      // u, v, radius in px
  int valid_pixels = 0;
  float score = 0.0f;  // higher = better
};

// Checks the settings before they reach OpenCV. Returns "" if they are valid,
// otherwise the reason. GaussianBlur needs an odd kernel; median_depth needs an odd
// window > 0 (an even one is read as the next odd size and breaks the score).
std::string validate_settings(const HoughParams & hough, int depth_window);

std::vector<cv::Vec3f> detect_circles(const cv::Mat & bgr, const HoughParams & params);

// depth_mm: 16UC1, millimetres; zeros are skipped.
DepthSample median_depth(const cv::Mat & depth_mm, int u, int v, int window);

cv::Point3d back_project(double u, double v, double z, const CameraIntrinsics & camera);

// Circles -> depth -> 3D -> score, best first. fixed_z > 0 replaces the camera depth.
std::vector<Candidate> find_candidates(
  const cv::Mat & bgr, const cv::Mat & depth_mm, const CameraIntrinsics & camera,
  const HoughParams & hough, int depth_window, double fixed_z);

}  // namespace grasp_point_cv
