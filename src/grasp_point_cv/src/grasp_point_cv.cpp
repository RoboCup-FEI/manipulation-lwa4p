#include "grasp_point_cv/grasp_point_cv.hpp"

#include <algorithm>
#include <cstdint>
#include <string>
#include <vector>

#include <opencv2/imgproc.hpp>

namespace grasp_point_cv
{

std::string validate_settings(const HoughParams & hough, int depth_window)
{
  if (hough.blur_kernel <= 0 || hough.blur_kernel % 2 == 0) {
    return "hough.blur_kernel must be odd and > 0, got " + std::to_string(hough.blur_kernel);
  }
  if (hough.dp <= 0.0) {
    return "hough.dp must be > 0, got " + std::to_string(hough.dp);
  }
  if (hough.min_dist_ratio <= 0.0) {
    return "hough.min_dist_ratio must be > 0, got " + std::to_string(hough.min_dist_ratio);
  }
  if (hough.canny_threshold <= 0.0 || hough.accumulator_threshold <= 0.0) {
    return "hough.canny_threshold and hough.accumulator_threshold must be > 0";
  }
  if (hough.min_radius < 0 || hough.min_radius > hough.max_radius) {
    return "need 0 <= hough.min_radius <= hough.max_radius, got " +
           std::to_string(hough.min_radius) + " and " + std::to_string(hough.max_radius);
  }
  if (depth_window <= 0 || depth_window % 2 == 0) {
    return "depth_window must be odd and > 0, got " + std::to_string(depth_window);
  }
  return "";
}

std::vector<cv::Vec3f> detect_circles(const cv::Mat & bgr, const HoughParams & params)
{
  cv::Mat gray;
  cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
  cv::GaussianBlur(gray, gray, cv::Size(params.blur_kernel, params.blur_kernel), 0);

  std::vector<cv::Vec3f> circles;
  cv::HoughCircles(
    gray, circles, cv::HOUGH_GRADIENT, params.dp, gray.rows * params.min_dist_ratio,
    params.canny_threshold, params.accumulator_threshold, params.min_radius, params.max_radius);
  return circles;
}

// Median of the non-zero pixels in a window x window square around (u, v).
DepthSample median_depth(const cv::Mat & depth_mm, int u, int v, int window)
{
  const int half = window / 2;  // 5 -> 2: from u-2 to u+2
  std::vector<std::uint16_t> values;
  for (int y = v - half; y <= v + half; y++) {
    for (int x = u - half; x <= u + half; x++) {
      if (x < 0 || x >= depth_mm.cols || y < 0 || y >= depth_mm.rows) {
        continue;  // outside the image
      }
      const std::uint16_t value = depth_mm.at<std::uint16_t>(y, x);
      if (value != 0) {  // 0 = no depth
        values.push_back(value);
      }
    }
  }

  DepthSample sample;
  sample.valid_pixels = static_cast<int>(values.size());
  if (values.empty()) {
    return sample;  // depth_m stays 0
  }
  std::sort(values.begin(), values.end());
  const size_t n = values.size();
  const double median_mm =
    (n % 2 != 0) ? values[n / 2] : (static_cast<double>(values[n / 2 - 1]) + values[n / 2]) / 2.0;
  sample.depth_m = median_mm / 1000.0;  // mm -> m
  return sample;
}

cv::Point3d back_project(double u, double v, double z, const CameraIntrinsics & camera)
{
  return cv::Point3d((u - camera.cx) * z / camera.fx, (v - camera.cy) * z / camera.fy, z);
}

// Circles -> depth -> 3D -> score, best first.
std::vector<Candidate> find_candidates(
  const cv::Mat & bgr, const cv::Mat & depth_mm, const CameraIntrinsics & camera,
  const HoughParams & hough, int depth_window, double fixed_z)
{
  std::vector<Candidate> candidates;
  const std::vector<cv::Vec3f> circles = detect_circles(bgr, hough);
  const int window_pixels = depth_window * depth_window;  // 5x5 = 25

  for (size_t i = 0; i < circles.size(); i++) {
    const int u = cvRound(circles[i][0]);
    const int v = cvRound(circles[i][1]);

    DepthSample sample;
    if (fixed_z > 0.0) {  // stub for a bag without depth
      sample.depth_m = fixed_z;
      sample.valid_pixels = window_pixels;
    } else {
      sample = median_depth(depth_mm, u, v, depth_window);
    }
    if (sample.depth_m <= 0.0) {
      continue;  // no depth at this circle
    }

    Candidate candidate;
    candidate.position = back_project(u, v, sample.depth_m, camera);
    candidate.circle = circles[i];
    candidate.valid_pixels = sample.valid_pixels;
    // Hough order (first = stronger) x share of valid depth pixels
    candidate.score = (1.0f / (1.0f + static_cast<float>(i))) *
                      (static_cast<float>(sample.valid_pixels) / static_cast<float>(window_pixels));
    candidates.push_back(candidate);
  }

  std::sort(candidates.begin(), candidates.end(), [](const Candidate & a, const Candidate & b) {
    return a.score > b.score;
  });
  return candidates;
}

}  // namespace grasp_point_cv
