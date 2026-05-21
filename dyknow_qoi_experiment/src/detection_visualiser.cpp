#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>

#include "dyknow_qoi_interfaces/msg/target_detection.hpp"

class DetectionVisualiser : public rclcpp::Node
{
public:
  DetectionVisualiser(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("detection_visualiser", options)
  {
    // Initialize message_filters subscribers
    image_sub_.subscribe(this, "image_raw");
    detection_sub_.subscribe(this, "target_detection");

    // Synchronize the image and the detection based on their exact header timestamps
    // The queue size is 10
    sync_ = std::make_shared<message_filters::TimeSynchronizer<sensor_msgs::msg::Image, dyknow_qoi_interfaces::msg::TargetDetection>>(
      image_sub_, detection_sub_, 10);
    
    sync_->registerCallback(std::bind(&DetectionVisualiser::syncCallback, this, std::placeholders::_1, std::placeholders::_2));

    publisher_ = this->create_publisher<sensor_msgs::msg::Image>("image_annotated", 10);
    
    RCLCPP_INFO(this->get_logger(), "Detection Visualiser Initialized.");
  }

private:
  message_filters::Subscriber<sensor_msgs::msg::Image> image_sub_;
  message_filters::Subscriber<dyknow_qoi_interfaces::msg::TargetDetection> detection_sub_;
  std::shared_ptr<message_filters::TimeSynchronizer<sensor_msgs::msg::Image, dyknow_qoi_interfaces::msg::TargetDetection>> sync_;
  
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_;

  void syncCallback(
    const sensor_msgs::msg::Image::ConstSharedPtr& img_msg,
    const dyknow_qoi_interfaces::msg::TargetDetection::ConstSharedPtr& det_msg)
  {
    cv::Mat frame;
    try {
      // Always convert to BGR for drawing colored lines and text
      frame = cv_bridge::toCvCopy(img_msg, "bgr8")->image;
    } catch (cv_bridge::Exception &e) {
      RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
      return;
    }

    // Draw the UI Overlay
    cv::rectangle(frame, cv::Point(10, 10), cv::Point(350, 140), cv::Scalar(0, 0, 0), -1);
    
    std::string status = det_msg->is_detected ? "DETECTED" : "LOST";
    cv::Scalar status_color = det_msg->is_detected ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255);
    
    cv::putText(frame, "Status: " + status, cv::Point(20, 45), cv::FONT_HERSHEY_SIMPLEX, 0.8, status_color, 2);
    cv::putText(frame, "Good Matches: " + std::to_string(det_msg->good_match_count), cv::Point(20, 85), cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(255, 255, 255), 2);
    cv::putText(frame, "Inliers: " + std::to_string(det_msg->inlier_count), cv::Point(20, 125), cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(255, 255, 255), 2);

    // Draw the Bounding Box if detected
    if (det_msg->is_detected && det_msg->bounding_box.points.size() == 4) {
      std::vector<cv::Point> pts;
      for (const auto& pt : det_msg->bounding_box.points) {
        pts.push_back(cv::Point(pt.x, pt.y));
      }
      std::vector<std::vector<cv::Point>> polylines_pts = { pts };
      cv::polylines(frame, polylines_pts, true, cv::Scalar(0, 255, 0), 3, cv::LINE_AA);
    }

    // Publish the annotated image
    sensor_msgs::msg::Image::SharedPtr out_msg = cv_bridge::CvImage(img_msg->header, "bgr8", frame).toImageMsg();
    publisher_->publish(*out_msg);
  }
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DetectionVisualiser>());
  rclcpp::shutdown();
  return 0;
}