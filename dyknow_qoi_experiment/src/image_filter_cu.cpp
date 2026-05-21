#include "dyknow_qoi_experiment/image_filter_cu.hpp"
#include "rclcpp_components/register_node_macro.hpp"


namespace dyknow_qoi_experiment
{

ImageFilterCU::ImageFilterCU(const rclcpp::NodeOptions & options)
: node_(std::make_shared<dyknow_node::Node>("image_filter_cu", options))
{
  this->declare_parameter<std::string>("filter_type", "baseline");
  filter_type_ = this->get_parameter("filter_type").as_string();

  // Declare and map directly to the structs
  if (filter_type_ == "clahe") {
    this->declare_parameter<double>("clahe_clip_limit", 2.0);
    this->declare_parameter<int>("clahe_grid_size", 8);
    
    double clip_limit = this->get_parameter("clahe_clip_limit").as_double();
    int grid_size = this->get_parameter("clahe_grid_size").as_int();
    
    clahe_ = cv::createCLAHE(clip_limit, cv::Size(grid_size, grid_size));
  }
  else if (filter_type_ == "gaussian") {
    this->declare_parameter<int>("gaussian_ksize", 5);
    gaussian_ksize_ = this->get_parameter("gaussian_ksize").as_int();
    if (gaussian_ksize_ % 2 == 0) gaussian_ksize_ += 1;
  }
  else if (filter_type_ == "bilateral") {
    this->declare_parameter<int>("bilateral_d", 9);
    this->declare_parameter<double>("bilateral_sigma_color", 75.0);
    this->declare_parameter<double>("bilateral_sigma_space", 75.0);
    
    bilateral_d_ = this->get_parameter("bilateral_d").as_int();
    bilateral_sigma_color_ = this->get_parameter("bilateral_sigma_color").as_double();
    bilateral_sigma_space_ = this->get_parameter("bilateral_sigma_space").as_double();
  }

  subscription_ = this->create_subscription<sensor_msgs::msg::Image>(
    "image_raw", 10, std::bind(&ImageFilterCU::imageCallback, this, std::placeholders::_1));
  publisher_ = this->create_publisher<sensor_msgs::msg::Image>("image_filtered", 10);
}

rclcpp::node_interfaces::NodeBaseInterface::SharedPtr ImageFilterCU::get_node_base_interface() const
{
  return node_->get_node_base_interface();
}

void ImageFilterCU::imageCallback(std::shared_ptr<sensor_msgs::msg::Image> msg)
{
  cv::Mat frame_gray;
  try {
      frame_gray = cv_bridge::toCvCopy(msg, "mono8")->image;
  } catch (cv_bridge::Exception &e) {
      RCLCPP_ERROR(node_->get_logger(), "cv_bridge exception: %s", e.what());
      return;
  }

  cv::Mat processed_img;

  if (filter_type_ == "clahe") {
    clahe_->apply(frame_gray, processed_img);
  } 
  else if (filter_type_ == "gaussian") {
    cv::GaussianBlur(frame_gray, processed_img, cv::Size(gaussian_ksize_, gaussian_ksize_), 0);
  } 
  else if (filter_type_ == "bilateral") {
    cv::bilateralFilter(frame_gray, processed_img, bilateral_d_, bilateral_sigma_color_, bilateral_sigma_space_);
  } 
  else {
    processed_img = frame_gray;
  }

  sensor_msgs::msg::Image::SharedPtr out_msg = cv_bridge::CvImage(msg->header, "mono8", processed_img).toImageMsg();
  publisher_->publish(*out_msg);
}

} // namespace dyknow_qoi_experiment

RCLCPP_COMPONENTS_REGISTER_NODE(dyknow_qoi_experiment::ImageFilterCU)