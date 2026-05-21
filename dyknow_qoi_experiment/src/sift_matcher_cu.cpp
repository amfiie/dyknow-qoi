#include "dyknow_qoi_experiment/sift_matcher_cu.hpp"
#include "rclcpp_components/register_node_macro.hpp"


namespace dyknow_qoi_experiment
{

SiftMatcherCU::SiftMatcherCU(const rclcpp::NodeOptions & options)
: node_(std::make_shared<dyknow_node::Node>("sift_matcher_cu", options))
{
  subscription_ = node_->create_subscription<sensor_msgs::msg::Image, SiftMatcherCU>(
    10, &SiftMatcherCU::imageCallback, this);
  publisher_ = node_->create_publisher<dyknow_qoi_interfaces::msg::TargetDetection>(10);

  node_->declare_parameter("target_image_path", "");  // Declare a parameter for the target image path
  const std::string target_image_path = node_->get_parameter("target_image_path").as_string();

  cv::Mat target_img_bgr = cv::imread(target_image_path);
  if (target_img_bgr.empty()) {
    RCLCPP_ERROR(node_->get_logger(), "Failed to load target image from path: %s", target_image_path.c_str());
    return;
  }

  cv::Mat target_img_gray;
  cv::cvtColor(target_img_bgr, target_img_gray, cv::COLOR_BGR2GRAY);

  // Initialise SIFT
  sift_ = cv::SIFT::create();
  sift_->detectAndCompute(target_img_gray, cv::noArray(), target_kpts_, target_desc_);

  // Initialise BFMatcher
  bf_ = cv::BFMatcher(cv::NORM_L2);
}

rclcpp::node_interfaces::NodeBaseInterface::SharedPtr SiftMatcherCU::get_node_base_interface() const
{
  return node_->get_node_base_interface();
}

void SiftMatcherCU::imageCallback(std::shared_ptr<sensor_msgs::msg::Image> msg)
{
  cv::Mat frame_gray;
  try {
      frame_gray = cv_bridge::toCvCopy(msg, "mono8")->image;
  } catch (cv_bridge::Exception &e) {
      RCLCPP_ERROR(node_->get_logger(), "cv_bridge exception: %s", e.what());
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

  // 2. RANSAC and Homography
  if (good_matches.size() >= 4) {
    std::vector<cv::Point2f> target_pts, frame_pts;
    for (const auto & match : good_matches) {
      target_pts.push_back(target_kpts_[match.queryIdx].pt);
      frame_pts.push_back(frame_kpts[match.trainIdx].pt);
    }

    cv::Mat mask; 
    cv::Mat M = cv::findHomography(target_pts, frame_pts, cv::RANSAC, 5.0, mask);

    // 3. ONLY process geometry if M is valid
    if (!M.empty()) {
      int inlier_count = cv::countNonZero(mask);
      
      detection_msg.inlier_count = inlier_count;
      
      // Use absolute inliers instead of ratio for the boolean threshold! 
      // (Ratio flickers too much when total matches are low)
      detection_msg.is_detected = (inlier_count >= 10); 

      // 4. Calculate the Bounding Box Polygon
      // First, define the 4 corners of the original template image
      std::vector<cv::Point2f> obj_corners(4);
      obj_corners[0] = cv::Point2f(0, 0);
      obj_corners[1] = cv::Point2f(target_size_.width, 0);
      obj_corners[2] = cv::Point2f(target_size_.width, target_size_.height);
      obj_corners[3] = cv::Point2f(0, target_size_.height);

      // Project those 4 corners into the video frame using the Homography matrix M
      std::vector<cv::Point2f> scene_corners(4);
      cv::perspectiveTransform(obj_corners, scene_corners, M);

      // Populate the ROS 2 Polygon message
      geometry_msgs::msg::Polygon poly;
      for (int i = 0; i < 4; ++i) {
        geometry_msgs::msg::Point32 pt;
        pt.x = scene_corners[i].x;
        pt.y = scene_corners[i].y;
        pt.z = 0.0; // 2D image, Z is 0
        poly.points.push_back(pt);
      }
      
      detection_msg.bounding_box = poly;
    }
  }

  // Publish the message (whether detected or not, the planner needs the telemetry!)
  publisher_->publish(detection_msg);
}

} // namespace dyknow_qoi_experiment

RCLCPP_COMPONENTS_REGISTER_NODE(dyknow_qoi_experiment::SiftMatcherCU)
