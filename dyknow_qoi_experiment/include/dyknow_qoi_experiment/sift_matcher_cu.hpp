#pragma once

#include <rclcpp/rclcpp.hpp>
#include <opencv2/opencv.hpp>

#include "dyknow_node/node.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "dyknow_qoi_interfaces/msg/TargetDetection.hpp"


namespace dyknow_qoi_experiment
{

class SiftMatcherCU 
{
public:
  SiftMatcherCU(const rclcpp::NodeOptions & options);
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr get_node_base_interface() const;

private:
  void imageCallback(std::shared_ptr<sensor_msgs::msg::Image> msg);
  std::shared_ptr<dyknow_node::Node> node_;
  dyknow::Subscriber subscription_;
  dyknow::Publisher publisher_;

  cv::Size target_size_;
  cv::Ptr<cv::SIFT> sift_;
  std::vector<cv::KeyPoint> target_kpts_;
  cv::Mat target_desc_;
  cv::BFMatcher bf_;
};

} // namespace dyknow_qoi_experiment
