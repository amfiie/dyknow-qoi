#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/opencv.hpp>
#include <dyknow_node/node.hpp>


namespace dyknow_qoi_experiment
{

class ImageFilterSink 
{
public:
  ImageFilterSink(const rclcpp::NodeOptions & options);
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr get_node_base_interface() const;

private:
  void imageCallback(std::shared_ptr<sensor_msgs::msg::Image> & msg);
  
  dyknow::Publisher pub_;
  dyknow::Subscriber sub_;
  std::shared_ptr<dyknow::Node> node;

  std::string filter_type_;
  cv::Ptr<cv::CLAHE> clahe_;
  int gaussian_ksize_;

  int bilateral_diameter_;
  double bilateral_sigma_color_;
  double bilateral_sigma_space_;
};

} // namespace dyknow_qoi_experiment