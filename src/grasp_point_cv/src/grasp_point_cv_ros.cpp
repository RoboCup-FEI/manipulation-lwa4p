#include "grasp_point_cv/grasp_point_cv_ros.hpp"

#include <cmath>
#include <exception>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <cv_bridge/cv_bridge.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <std_msgs/msg/header.hpp>

namespace grasp_point_cv
{

GraspPointCvNode::GraspPointCvNode(const rclcpp::NodeOptions & options)
: Node("grasp_point_cv", options)
{
  // Topics and output frame.
  const auto color_topic =
    declare_parameter<std::string>("color_topic", "/camera/camera/color/image_raw");
  const auto depth_topic = declare_parameter<std::string>(
    "depth_topic", "/camera/camera/aligned_depth_to_color/image_raw");
  const auto info_topic =
    declare_parameter<std::string>("camera_info_topic", "/camera/camera/color/camera_info");
  frame_id_ = declare_parameter<std::string>("frame_id", "camera_color_optical_frame");

  // Hough settings; defaults come from HoughParams (the values tuned in the lab).
  hough_.blur_kernel = declare_parameter<int>("hough.blur_kernel", hough_.blur_kernel);
  hough_.dp = declare_parameter<double>("hough.dp", hough_.dp);
  hough_.min_dist_ratio = declare_parameter<double>("hough.min_dist_ratio", hough_.min_dist_ratio);
  hough_.canny_threshold =
    declare_parameter<double>("hough.canny_threshold", hough_.canny_threshold);
  hough_.accumulator_threshold =
    declare_parameter<double>("hough.accumulator_threshold", hough_.accumulator_threshold);
  hough_.min_radius = declare_parameter<int>("hough.min_radius", hough_.min_radius);
  hough_.max_radius = declare_parameter<int>("hough.max_radius", hough_.max_radius);

  // Depth and sync.
  depth_window_ = declare_parameter<int>("depth_window", depth_window_);
  fixed_z_ = declare_parameter<double>("fixed_z", fixed_z_);  // > 0: stub for a bag without depth
  max_sync_dt_ = declare_parameter<double>("max_sync_dt", max_sync_dt_);  // s

  // Refuse to start with settings that would crash OpenCV or give wrong scores.
  std::string error = validate_settings(hough_, depth_window_);
  if (error.empty() && max_sync_dt_ <= 0.0) {
    error = "max_sync_dt must be > 0, got " + std::to_string(max_sync_dt_);
  }
  if (error.empty() && fixed_z_ < 0.0) {
    error = "fixed_z must be >= 0 (0 = use the camera depth), got " + std::to_string(fixed_z_);
  }
  if (!error.empty()) {
    throw std::invalid_argument("invalid parameter: " + error);
  }

  color_sub_ = create_subscription<Image>(
    color_topic, 10, std::bind(&GraspPointCvNode::color_callback, this, std::placeholders::_1));
  depth_sub_ = create_subscription<Image>(
    depth_topic, 10, std::bind(&GraspPointCvNode::depth_callback, this, std::placeholders::_1));
  info_sub_ = create_subscription<CameraInfo>(
    info_topic, 10,
    std::bind(&GraspPointCvNode::camera_info_callback, this, std::placeholders::_1));
  debug_pub_ = create_publisher<Image>("~/debug_image", 1);
  service_ = create_service<GetGraspCandidates>(
    "~/get_grasp_candidates", std::bind(
                                &GraspPointCvNode::handle_get_grasp_candidates, this,
                                std::placeholders::_1, std::placeholders::_2));

  RCLCPP_INFO(get_logger(), "grasp_point_cv ready");
}

void GraspPointCvNode::color_callback(const Image::SharedPtr msg)
{
  cv::Mat image;
  try {
    image = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8)->image;
  } catch (const std::exception & e) {
    // An exception here would stop spin() and the whole node: skip the frame instead.
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 5000, "color image (%s) skipped: %s", msg->encoding.c_str(),
      e.what());
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  latest_rgb_ = image;
  latest_rgb_stamp_ = msg->header.stamp;
}

void GraspPointCvNode::depth_callback(const Image::SharedPtr msg)
{
  cv::Mat depth_mm;
  try {
    if (msg->encoding == sensor_msgs::image_encodings::TYPE_32FC1) {
      // Simulated cameras publish metres as float; the logic expects 16UC1 millimetres.
      cv::Mat depth_m = cv_bridge::toCvCopy(msg)->image;
      cv::patchNaNs(depth_m, 0.0);         // NaN = no depth -> 0
      depth_m.setTo(0.0, depth_m > 65.0);  // inf or beyond the 16-bit range -> 0
      depth_m.convertTo(depth_mm, CV_16UC1, 1000.0);
    } else {
      depth_mm = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::TYPE_16UC1)->image;
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 5000, "depth image (%s) skipped: %s", msg->encoding.c_str(),
      e.what());
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  latest_depth_ = depth_mm;
  latest_depth_stamp_ = msg->header.stamp;
}

void GraspPointCvNode::camera_info_callback(const CameraInfo::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  camera_.fx = msg->k[0];
  camera_.cx = msg->k[2];
  camera_.fy = msg->k[4];
  camera_.cy = msg->k[5];
}

void GraspPointCvNode::publish_debug_image(
  const cv::Mat & bgr, const std::vector<Candidate> & candidates,
  const builtin_interfaces::msg::Time & stamp)
{
  cv::Mat image = bgr.clone();
  for (const Candidate & candidate : candidates) {
    const cv::Point center(cvRound(candidate.circle[0]), cvRound(candidate.circle[1]));
    const int radius = cvRound(candidate.circle[2]);
    cv::circle(image, center, 1, cv::Scalar(0, 100, 100), 3, cv::LINE_AA);
    cv::circle(image, center, radius, cv::Scalar(255, 0, 255), 3, cv::LINE_AA);
    cv::putText(
      image, "Z=" + std::to_string(candidate.position.z).substr(0, 5), center + cv::Point(8, -8),
      cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 0, 255), 1);
  }

  std_msgs::msg::Header header;
  header.stamp = stamp;
  header.frame_id = frame_id_;
  debug_pub_->publish(*cv_bridge::CvImage(header, "bgr8", image).toImageMsg());
}

void GraspPointCvNode::handle_get_grasp_candidates(
  const std::shared_ptr<GetGraspCandidates::Request> /*request*/,
  std::shared_ptr<GetGraspCandidates::Response> response)
{
  // Copy the latest data under the lock, so the callbacks can keep writing.
  cv::Mat image;
  cv::Mat depth_image;
  builtin_interfaces::msg::Time rgb_stamp;
  builtin_interfaces::msg::Time depth_stamp;
  CameraIntrinsics camera;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    image = latest_rgb_.clone();
    depth_image = latest_depth_.clone();
    rgb_stamp = latest_rgb_stamp_;
    depth_stamp = latest_depth_stamp_;
    camera = camera_;
  }

  response->success = false;
  response->poses.header.frame_id = frame_id_;

  if (image.empty()) {
    response->message = "no color frame received yet";
    return;
  }
  if (camera.fx <= 0.0 || camera.fy <= 0.0) {
    response->message = "no camera_info received yet";
    return;
  }
  const bool use_depth = fixed_z_ <= 0.0;
  if (use_depth) {
    if (depth_image.empty()) {
      response->message = "no aligned depth frame received yet";
      return;
    }
    const double dt = std::abs((rclcpp::Time(rgb_stamp) - rclcpp::Time(depth_stamp)).seconds());
    if (dt > max_sync_dt_) {
      response->message = "color and depth not synchronized, dt = " + std::to_string(dt) + " s";
      return;
    }
    if (depth_image.size() != image.size()) {
      // Without align_depth the depth pixel (u, v) is not the color pixel (u, v): wrong Z.
      response->message = "color " + std::to_string(image.cols) + "x" + std::to_string(image.rows) +
                          " and depth " + std::to_string(depth_image.cols) + "x" +
                          std::to_string(depth_image.rows) +
                          " differ in size, is align_depth enabled?";
      return;
    }
  }

  response->poses.header.stamp = rgb_stamp;  // capture time, not now()

  const std::vector<Candidate> candidates =
    find_candidates(image, depth_image, camera, hough_, depth_window_, fixed_z_);
  publish_debug_image(image, candidates, rgb_stamp);

  if (candidates.empty()) {
    response->message = "no circles with valid depth found";
    return;
  }

  for (const Candidate & candidate : candidates) {
    geometry_msgs::msg::Pose pose;
    pose.position.x = candidate.position.x;
    pose.position.y = candidate.position.y;
    pose.position.z = candidate.position.z;
    pose.orientation.w = 1.0;  // circle: theta = 0 -> identity quaternion
    response->poses.poses.push_back(pose);
    response->scores.push_back(candidate.score);
    RCLCPP_INFO(
      get_logger(), "u=%.0f v=%.0f r=%.0f | X=%.3f Y=%.3f Z=%.3f m | depth px %d | score %.3f",
      candidate.circle[0], candidate.circle[1], candidate.circle[2], candidate.position.x,
      candidate.position.y, candidate.position.z, candidate.valid_pixels, candidate.score);
  }

  response->success = true;
  response->message = "found " + std::to_string(candidates.size()) + " candidates" +
                      (use_depth ? "" : " [FIXED Z STUB]");
}

}  // namespace grasp_point_cv
