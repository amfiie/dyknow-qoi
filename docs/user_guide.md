# User Guide

## Create Custom Dyknow Package

### Create Package
Create the ROS 2 package
```bash
ros2 pkg create my_custom_pkg --build-type ament_cmake --dependencies dyknow_qoi_interfaces dyknow_qoi_manager dyknow_qoi_monitor
```

Create the required folders
```
cd my_custom_pkg && mkdir launch msg
```

### Create Custom CU

include/my_custom_pkg/my_custom_cu.hpp
```hpp
#pragma once

#include <rclcpp/rclcpp.hpp>
#include <dyknow_node/node.hpp>


namespace my_custom_pkg {

class MyCustomCU 
{
public:
    MyCustomCU(const rclcpp::NodeOptions & options);
    rclcpp::node_interfaces::NodeBaseInterface::SharedPtr get_node_base_interface() const;

private:
    std::shared_ptr<dyknow::Node> node;

    // Example Fields
    void timerCallback();
    dyknow::Publisher pub_;
    dyknow::Subsriber sub_;
    rclcpp::TimerBase::SharedPtr timer_;

    // Custom Fields
};

} // namespace my_custom_pkg

```

src/my_custom_cu.cpp
```cpp
#include "my_custom_pkg/my_custom_cu.hpp"
#include <rclcpp_components/register_node_macro.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>


namespace dyknow_qoi_experiment {

MyCustomCU::MyCustomCU(const rclcpp::NodeOptions & options)
: node(std::make_shared<dyknow::Node>("my_custom_cu", options))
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
    // 1. Initialize the start time on the very first frame
    if (first_frame_) {
        start_time_ = node->now();
        first_frame_ = false;
        RCLCPP_INFO(node->get_logger(), "Starting 90-second Alpha-Fade Scenario!");
    }

    // 2. Calculate elapsed time and loop it every 90 seconds
    double elapsed_seconds = (node->now() - start_time_).seconds();
    double cycle_time = std::fmod(elapsed_seconds, 90.0);

    double alpha = 1.0;

    // 3. The Transition Logic
    if (cycle_time < 27.0) {
        // Phase 1: Stable Daylight
        alpha = 1.0;
    } 
    else if (cycle_time < 30.0) {
        // Transition 1: Fast fade down (1.0 to 0.2 over 3 seconds)
        double progress = (cycle_time - 27.0) / 3.0; // Goes from 0.0 to 1.0
        alpha = 1.0 - (progress * 0.8);
    } 
    else if (cycle_time < 57.0) {
        // Phase 2: Stable Darkness
        alpha = 0.2;
    } 
    else if (cycle_time < 60.0) {
        // Transition 2: Fast fade up (0.2 to 1.0 over 3 seconds)
        double progress = (cycle_time - 57.0) / 3.0; // Goes from 0.0 to 1.0
        alpha = 0.2 + (progress * 0.8);
    } 
    else {
        // Phase 3: Stable Daylight
        alpha = 1.0;
    }

    cv::Mat scaled;
    cv::convertScaleAbs(frame_, scaled, alpha, 0);

    std_msgs::msg::Header header;
    header.stamp = this->node->get_clock()->now();
    header.frame_id = "camera_source";
    sensor_msgs::msg::Image::SharedPtr msg = cv_bridge::CvImage(header, "bgr8", scaled).toImageMsg();

    // Publish the image message
    pub_.publish(*msg);
}

} // namespace dyknow_qoi_experiment

RCLCPP_COMPONENTS_REGISTER_NODE(dyknow_qoi_experiment::CameraSource)

```
