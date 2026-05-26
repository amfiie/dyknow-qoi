#include "dyknow_qoi_experiment/camera_source.hpp"
#include <rclcpp_components/register_node_macro.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <filesystem>


using namespace std::chrono_literals;
namespace fs = std::filesystem;

namespace dyknow_qoi_experiment {

CameraSource::CameraSource(const rclcpp::NodeOptions & options)
: node(std::make_shared<dyknow::Node>("camera_source", options))
{
    pub_ = node->create_publisher<sensor_msgs::msg::Image>(1000);
    timer_ = node->create_wall_timer(66ms, std::bind(&CameraSource::timerCallback, this));

    std::string pkg_share_dir = ament_index_cpp::get_package_share_directory("dyknow_qoi_experiment");
    fs::path image_path = fs::path(pkg_share_dir) / "data" / "car.jpg";
    cv::Mat image = cv::imread(image_path.string());
    if (image.empty()) {
        RCLCPP_ERROR(node->get_logger(), "Failed to load image from path: %s", image_path.string().c_str());
    } else {
        RCLCPP_INFO(node->get_logger(), "Successfully loaded image from path: %s", image_path.string().c_str());
    }
    
    cv::Rect crop_roi(0, 1500, 1000, 1000); // Crops car in a nice square
    frame_ = image(crop_roi).clone();
}

rclcpp::node_interfaces::NodeBaseInterface::SharedPtr CameraSource::get_node_base_interface() const
{
  return node->get_node_base_interface();
}

void CameraSource::timerCallback()
{
    cv::Mat scaled;
    cv::convertScaleAbs(frame_, scaled, alpha_, 0);
    alpha_ -= decrement_;
    if (alpha_ < 0.2) {alpha_ = 1.0;}

    std_msgs::msg::Header header;
    header.stamp = this->node->get_clock()->now();
    header.frame_id = "camera_source";
    sensor_msgs::msg::Image::SharedPtr msg = cv_bridge::CvImage(header, "bgr8", scaled).toImageMsg();

    // Publish the image message
    pub_.publish(*msg);
}

} // namespace dyknow_qoi_experiment

RCLCPP_COMPONENTS_REGISTER_NODE(dyknow_qoi_experiment::CameraSource)
