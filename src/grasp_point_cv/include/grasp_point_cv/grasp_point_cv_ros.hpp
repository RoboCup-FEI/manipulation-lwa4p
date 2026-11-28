#ifndef GRASP_POINT_CV__GRASP_POINT_CV_ROS_HPP_
#define GRASP_POINT_CV__GRASP_POINT_CV_ROS_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <builtin_interfaces/msg/time.hpp>
#include <opencv2/core.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "grasp_point_cv/grasp_point_cv.hpp"
#include "grasp_point_cv_interfaces/srv/get_grasp_candidates.hpp"

namespace grasp_point_cv
{

// ROS layer: subscriptions, service, debug image. The math lives in grasp_point_cv.hpp.
class GraspPointCvNode : public rclcpp::Node
{
public:
  explicit GraspPointCvNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  using Image = sensor_msgs::msg::Image;
  using CameraInfo = sensor_msgs::msg::CameraInfo;
  using GetGraspCandidates = grasp_point_cv_interfaces::srv::GetGraspCandidates;

  void colorCallback(const Image::SharedPtr msg);
  void depthCallback(const Image::SharedPtr msg);
  void cameraInfoCallback(const CameraInfo::SharedPtr msg);
  void handleGetGraspCandidates(
    const std::shared_ptr<GetGraspCandidates::Request> request,
    std::shared_ptr<GetGraspCandidates::Response> response);
  void publishDebugImage(
    const cv::Mat & bgr, const std::vector<Candidate> & candidates,
    const builtin_interfaces::msg::Time & stamp);

  // Settings, read from ROS parameters in the constructor.
  std::string frame_id_;
  HoughParams hough_;
  int depth_window_ = 5;
  double fixed_z_ = 0.0;
  double max_sync_dt_ = 0.1;

  // Latest data from the callbacks, guarded by mutex_.
  std::mutex mutex_;
  cv::Mat latest_rgb_;
  cv::Mat latest_depth_;
  builtin_interfaces::msg::Time latest_rgb_stamp_;
  builtin_interfaces::msg::Time latest_depth_stamp_;
  CameraIntrinsics camera_;

  rclcpp::Subscription<Image>::SharedPtr color_sub_;
  rclcpp::Subscription<Image>::SharedPtr depth_sub_;
  rclcpp::Subscription<CameraInfo>::SharedPtr info_sub_;
  rclcpp::Publisher<Image>::SharedPtr debug_pub_;
  rclcpp::Service<GetGraspCandidates>::SharedPtr service_;
};

}  // namespace grasp_point_cv

#endif  // GRASP_POINT_CV__GRASP_POINT_CV_ROS_HPP_
