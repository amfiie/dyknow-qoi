#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/opencv.hpp>
#include <dyknow_node/node.hpp>


namespace dyknow_qoi_experiment {

class CameraSource 
{
public:
    CameraSource(const rclcpp::NodeOptions & options);
    rclcpp::node_interfaces::NodeBaseInterface::SharedPtr get_node_base_interface() const;

private:
    void timerCallback();

    dyknow::Publisher pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::shared_ptr<dyknow::Node> node;

    cv::Mat frame_;
    rclcpp::Time start_time_;
    bool first_frame_ = true;
};

} // namespace dyknow_qoi_experiment
