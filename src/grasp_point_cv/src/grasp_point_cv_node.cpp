#include <exception>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "grasp_point_cv/grasp_point_cv_ros.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    rclcpp::spin(std::make_shared<grasp_point_cv::GraspPointCvNode>());
  } catch (const std::exception & e) {
    // Invalid parameters (or a wrong parameter type in the YAML): log and exit, no crash.
    RCLCPP_FATAL(rclcpp::get_logger("grasp_point_cv"), "%s", e.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}
