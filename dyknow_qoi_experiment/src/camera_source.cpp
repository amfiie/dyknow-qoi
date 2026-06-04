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
    // Initialize the start time on the very first frame
    if (first_frame_) {
        start_time_ = node->now();
        first_frame_ = false;
        RCLCPP_INFO(node->get_logger(), "Starting 120-second Complete Environmental Scenario!");
    }

    // Calculate elapsed time and loop it every 120 seconds
    double elapsed_seconds = (node->now() - start_time_).seconds();
    double cycle_time = std::fmod(elapsed_seconds, 120.0);

    double alpha = 1.0;
    double noise_stddev = 0.0;

    // The Transition Logic
    if (cycle_time < 20.0) {
        // Phase 1: Stable Daylight (Target; Cheapest / No Filter)
        alpha = 1.0;
        noise_stddev = 0.0;
    }
    else if (cycle_time < 30.0) {
        // Transition 1: Auto-ISO kicks in, adding noise and shadows
        double progress = (cycle_time - 20.0) / 10.0; // Goes from 0.0 to 1.0
        alpha = 1.0 - (progress * 0.8);
        noise_stddev = progress * 15.0; // Ramps noise standard deviation to 40
    } 
    else if (cycle_time < 50.0) {
        // Phase 2: Shadows + Heavy Noise (Target; Bilateral / Gaussian)
        alpha = 0.2;
        noise_stddev = 15.0;
    }
    else if (cycle_time < 60.0) {
        // Transition 2: Back into daylight (Noise fades, light returns)
        double progress = (cycle_time - 50.0) / 10.0;
        alpha = 0.2 + (progress * 0.8);
        noise_stddev = 15.0 * (1.0 - progress);
    } else {
        // Phase 3: Stable Daylight Recovery (Target: Returns to Cheapest Filter)
        alpha = 1.0;
        noise_stddev = 0.0;
    }

    cv::Mat processed_frame;

    cv::convertScaleAbs(frame_, processed_frame, alpha, 0);

    if (noise_stddev > 0.1) {
        cv::Mat noise(processed_frame.size(), processed_frame.type());
        cv::randn(noise, cv::Scalar::all(0), cv::Scalar::all(noise_stddev));
        cv::add(processed_frame, noise, processed_frame, cv::noArray(), processed_frame.type());
    }

    std_msgs::msg::Header header;
    header.stamp = this->node->get_clock()->now();
    header.frame_id = "camera_source";
    sensor_msgs::msg::Image::SharedPtr msg = cv_bridge::CvImage(header, "bgr8", processed_frame).toImageMsg();

    // Publish the image message
    pub_.publish(*msg);
}

} // namespace dyknow_qoi_experiment

RCLCPP_COMPONENTS_REGISTER_NODE(dyknow_qoi_experiment::CameraSource)
