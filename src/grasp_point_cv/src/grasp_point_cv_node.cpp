#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "grasp_point_cv/grasp_point_cv_ros.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<grasp_point_cv::GraspPointCvNode>());
  rclcpp::shutdown();
  return 0;
}
