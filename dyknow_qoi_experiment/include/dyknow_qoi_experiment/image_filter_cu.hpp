#pragma once

#include <rclcpp/rclcpp.hpp>
#include <opencv2/opencv.hpp>

#include "dyknow_node/node.hpp"
#include "sensor_msgs/msg/image.hpp"


namespace dyknow_qoi_experiment
{

class ImageFilterCU 
{
public:
  ImageFilterCU(const rclcpp::NodeOptions & options);
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr get_node_base_interface() const;

private:
  void imageCallback(std::shared_ptr<sensor_msgs::msg::Image> msg);
  std::shared_ptr<dyknow_node::Node> node_;
  dyknow::Subscriber subscription_;
  dyknow::Publisher publisher_;

  std::string filter_type_;
  cv::Ptr<cv::CLAHE> clahe_;
  int gaussian_ksize_;
  int bilateral_d_;
  double bilateral_sigma_color_;
  double bilateral_sigma_space_;
};

} // namespace dyknow_qoi_experiment