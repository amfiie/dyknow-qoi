#include "dyknow_qoi_experiment/sift_matcher_sink.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <filesystem>


namespace fs = std::filesystem;

namespace dyknow_qoi_experiment
{

SiftMatcherSink::SiftMatcherSink(const rclcpp::NodeOptions & options)
: node(std::make_shared<dyknow::Node>("sift_matcher_sink", options))
{
  sub_ = node->create_subscription<sensor_msgs::msg::Image, SiftMatcherSink>(
    1000, &SiftMatcherSink::imageCallback, this);
  pub_ = node->create_publisher<dyknow_qoi_interfaces::msg::TargetDetection>(1000);

  // node->declare_parameter("target_image_name", "yugo.png");  // Declare a parameter for the target image path
  // const std::string target_image_name = node_->get_parameter("target_image_name").as_string();

  std::string pkg_share_dir = ament_index_cpp::get_package_share_directory("dyknow_qoi_experiment");
  fs::path image_path = fs::path(pkg_share_dir) / "data" / "car.jpg";
  cv::Mat image = cv::imread(image_path.string());
  if (image.empty()) {
    RCLCPP_ERROR(node->get_logger(), "Failed to load image from path: %s", image_path.string().c_str());
  } else {
    RCLCPP_INFO(node->get_logger(), "Successfully loaded image from path: %s", image_path.string().c_str());
  }
  
  cv::Rect crop_roi(405, 2035, 150, 150); // The exact location of yugo logo
  cv::Mat target_img_bgr = image(crop_roi).clone();
  cv::Mat target_img_gray;
  cv::cvtColor(target_img_bgr, target_img_gray, cv::COLOR_BGR2GRAY);

  target_size_ = target_img_gray.size();

  // Initialise SIFT
  sift_ = cv::SIFT::create();
  sift_->detectAndCompute(target_img_gray, cv::noArray(), target_kpts_, target_desc_);

  // Initialise BFMatcher
  bf_ = cv::BFMatcher(cv::NORM_L2);
}

rclcpp::node_interfaces::NodeBaseInterface::SharedPtr SiftMatcherSink::get_node_base_interface() const
{
  return node->get_node_base_interface();
}

void SiftMatcherSink::imageCallback(std::shared_ptr<sensor_msgs::msg::Image> & msg)
{
  cv::Mat frame_gray;
  try {
      frame_gray = cv_bridge::toCvCopy(msg, "mono8")->image;
  } catch (cv_bridge::Exception &e) {
      RCLCPP_ERROR(node->get_logger(), "cv_bridge exception: %s", e.what());
      return;
  }

  // Detect features on the frame
  std::vector<cv::KeyPoint> frame_kpts;
  cv::Mat frame_desc;
  sift_->detectAndCompute(frame_gray, cv::noArray(), frame_kpts, frame_desc);

  // Match descriptors (k=2 for Lowe's Ratio Test)
  std::vector<std::vector<cv::DMatch>> knn_matches;
  bf_.knnMatch(target_desc_, frame_desc, knn_matches, 2);

  std::vector<cv::DMatch> good_matches;
  for (const auto & match : knn_matches) {
    if (match.size() == 2 && match[0].distance < 0.75 * match[1].distance) {
      good_matches.push_back(match[0]);
    }
  }

  // 1. Initialize the message with default "Not Detected" values
  dyknow_qoi_interfaces::msg::TargetDetection detection_msg;
  detection_msg.header = msg->header;
  detection_msg.header.frame_id = "camera_frame"; 
  detection_msg.target_label = "aruco_marker";
  detection_msg.good_match_count = static_cast<int>(good_matches.size());
  detection_msg.inlier_count = 0;
  detection_msg.is_detected = false;
  detection_msg.bounding_box.points.clear(); 

  if (good_matches.size() > 4) {
      std::vector<cv::Point2f> src_pts;
      std::vector<cv::Point2f> dst_pts;

      for (const auto& match : good_matches) {
          src_pts.push_back(target_kpts_[match.queryIdx].pt);
          dst_pts.push_back(frame_kpts[match.trainIdx].pt);
      }

      // 1. Calculate the Homography Matrix (M)
      cv::Mat mask;
      cv::Mat M = cv::findHomography(src_pts, dst_pts, cv::RANSAC, 5.0, mask);

      if (!M.empty()) {
          int inlier_count = cv::countNonZero(mask);
          detection_msg.inlier_count = inlier_count;

          // 2. If it's a solid match, transform the bounding box!
          if (inlier_count > 10) { 
              // The size of your template image (e.g., 150x150)
              int h = target_size_.height;
              int w = target_size_.width;
              
              std::vector<cv::Point2f> template_corners = {
                  cv::Point2f(0, 0),
                  cv::Point2f(0, h - 1),
                  cv::Point2f(w - 1, h - 1),
                  cv::Point2f(w - 1, 0)
              };

              std::vector<cv::Point2f> transformed_corners;
              
              // 3. Apply the M matrix to the template corners
              cv::perspectiveTransform(template_corners, transformed_corners, M);

              // 4. Pack the 4 resulting points into the ROS 2 Polygon message
              for (const auto& pt : transformed_corners) {
                  geometry_msgs::msg::Point32 p;
                  p.x = pt.x;
                  p.y = pt.y;
                  p.z = 0.0; // Polygons are 3D, but images are 2D, so Z is always 0
                  detection_msg.bounding_box.points.push_back(p);
              }
              
              detection_msg.is_detected = true;
          }
      }
  }

  // Publish the message (whether detected or not, the planner needs the telemetry!)
  pub_.publish(detection_msg);
}

} // namespace dyknow_qoi_experiment

RCLCPP_COMPONENTS_REGISTER_NODE(dyknow_qoi_experiment::SiftMatcherSink)
