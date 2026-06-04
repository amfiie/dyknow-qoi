#include "dyknow_qoi_experiment/image_filter_sink.hpp"
#include "rclcpp_components/register_node_macro.hpp"


namespace dyknow_qoi_experiment
{

ImageFilterSink::ImageFilterSink(const rclcpp::NodeOptions & options)
: node(std::make_shared<dyknow::Node>("image_filter_sink", options))
{
  node->declare_parameter<std::string>("filter_type", "gaussian");
  filter_type_ = node->get_parameter("filter_type").as_string();

  // Declare and map directly to the structs
  if (filter_type_ == "clahe") {
    node->declare_parameter<double>("clahe_clip_limit", 2.0);
    node->declare_parameter<int>("clahe_grid_size", 8);
    
    double clip_limit = node->get_parameter("clahe_clip_limit").as_double();
    int grid_size = node->get_parameter("clahe_grid_size").as_int();
    
    clahe_ = cv::createCLAHE(clip_limit, cv::Size(grid_size, grid_size));
  }
  else if (filter_type_ == "gaussian") {
    node->declare_parameter<int>("gaussian_ksize", 5);
    gaussian_ksize_ = node->get_parameter("gaussian_ksize").as_int();
    if (gaussian_ksize_ % 2 == 0) gaussian_ksize_ += 1;
  }
  else if (filter_type_ == "bilateral") {
    node->declare_parameter<int>("bilateral_diameter", 9);
    node->declare_parameter<double>("bilateral_sigma_color", 75.0);
    node->declare_parameter<double>("bilateral_sigma_space", 75.0);
    
    bilateral_diameter_ = node->get_parameter("bilateral_diameter").as_int();
    bilateral_sigma_color_ = node->get_parameter("bilateral_sigma_color").as_double();
    bilateral_sigma_space_ = node->get_parameter("bilateral_sigma_space").as_double();
  }
  else if (filter_type_ != "none") {
    RCLCPP_WARN(node->get_logger(), "Unknown filter type '%s'. Defaulting to no filter.", filter_type_.c_str());
    filter_type_ = "none";
  }
  sub_ = node->create_subscription<sensor_msgs::msg::Image>(
    1000, &ImageFilterSink::imageCallback, this);
  pub_ = node->create_publisher<sensor_msgs::msg::Image>(1000);
}

rclcpp::node_interfaces::NodeBaseInterface::SharedPtr ImageFilterSink::get_node_base_interface() const
{
  return node->get_node_base_interface();
}

void ImageFilterSink::imageCallback(std::shared_ptr<sensor_msgs::msg::Image> & msg)
{
  cv::Mat frame_gray;
  try {
      frame_gray = cv_bridge::toCvCopy(msg, "mono8")->image;
  } catch (cv_bridge::Exception &e) {
      RCLCPP_ERROR(node->get_logger(), "cv_bridge exception: %s", e.what());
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
    cv::bilateralFilter(frame_gray, processed_img, bilateral_diameter_, bilateral_sigma_color_, bilateral_sigma_space_);
  }
  else {
    processed_img = frame_gray;
  }

  sensor_msgs::msg::Image::SharedPtr out_msg = cv_bridge::CvImage(msg->header, "mono8", processed_img).toImageMsg();
  pub_.publish(*out_msg);
}

} // namespace dyknow_qoi_experiment

RCLCPP_COMPONENTS_REGISTER_NODE(dyknow_qoi_experiment::ImageFilterSink)
