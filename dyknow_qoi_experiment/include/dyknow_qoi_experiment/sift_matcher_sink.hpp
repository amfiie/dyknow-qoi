#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/opencv.hpp>
#include <dyknow_node/node.hpp>
#include "dyknow_qoi_interfaces/msg/target_detection.hpp"


namespace dyknow_qoi_experiment
{

class SiftMatcherSink 
{
public:
  SiftMatcherSink(const rclcpp::NodeOptions & options);
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr get_node_base_interface() const;

private:
  void imageCallback(std::shared_ptr<sensor_msgs::msg::Image> & msg);
  double calculateIoU(const std::vector<cv::Point2f>& pred, const std::vector<cv::Point2f>& gt);
  
  dyknow::Publisher pub_;
  dyknow::Subscriber sub_;
  std::shared_ptr<dyknow::Node> node;

  cv::Size target_size_;
  cv::Ptr<cv::SIFT> sift_;
  std::vector<cv::KeyPoint> target_kpts_;
  cv::Mat target_desc_;
  cv::BFMatcher bf_;
};

} // namespace dyknow_qoi_experiment
