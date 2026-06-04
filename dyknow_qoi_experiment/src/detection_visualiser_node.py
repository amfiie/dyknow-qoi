#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from dyknow_qoi_interfaces.msg import TargetDetection, Quality, EpisodeMeta

import cv2
import numpy as np
from cv_bridge import CvBridge, CvBridgeError
import message_filters

class DetectionVisualiserNode(Node):
    def __init__(self):
        super().__init__('detection_visualiser_node')
        
        self.bridge = CvBridge()
        
        # --- Asynchronous State Variables ---
        self.latest_accuracy = 0.0
        
        # NEW: Episode Meta State Variables
        self.episode_count = -1
        self.quality_satisfied = True
        self.pipeline_cost = 0.0
        self.last_reconfig_time = 0.0

        # 1. Initialize message_filters subscribers for the fast video pipeline
        self.image_sub = message_filters.Subscriber(self, Image, 'image_raw', qos_profile=10)
        self.detection_sub = message_filters.Subscriber(self, TargetDetection, 'target_detection', qos_profile=10)

        # 2. Use standard ROS 2 subscribers for QoI & Meta (Decoupled from video sync!)
        self.create_subscription(Quality, '/quality_observations', self.quality_callback, 10)
        self.create_subscription(EpisodeMeta, '/episode_meta', self.episode_meta_callback, 10)

        # 3. Synchronize ONLY the image and detection
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [self.image_sub, self.detection_sub], queue_size=10, slop=0.1)
        self.sync.registerCallback(self.sync_callback)
        
        self.get_logger().info('Detection Visualiser (OpenCV) Initialized with Episode Meta.')

    # --- Background Topic Callbacks ---
    def quality_callback(self, msg: Quality):
        if msg.target_label == 'target_detection':
            self.latest_accuracy = msg.accuracy_mean

    def episode_meta_callback(self, msg: EpisodeMeta):
        self.episode_count = msg.episode_count
        self.quality_satisfied = msg.quality_satisfied
        
        # Safely extract cost depending on the struct implementation
        try:
            self.pipeline_cost = msg.spawn_labour_cost + msg.ongoing_upkeep_cost
        except AttributeError:
            self.pipeline_cost = getattr(msg, 'labour_cost', 0.0) + getattr(msg, 'upkeep_cost', 0.0)

        # If a topology change occurred, record the timestamp to trigger the UI flash
        if msg.new_topology:
            self.last_reconfig_time = self.get_clock().now().nanoseconds / 1e9

    # --- Video Processing Callback ---
    def sync_callback(self, img_msg: Image, det_msg: TargetDetection):
        current_time_s = self.get_clock().now().nanoseconds / 1e9

        # Convert ROS Image to OpenCV image (BGR)
        try:
            frame = self.bridge.imgmsg_to_cv2(img_msg, "bgr8")
        except CvBridgeError as e:
            self.get_logger().error(f"cv_bridge exception: {e}")
            return

        # --- Draw the Main UI Overlay ---
        # Expanded the box height to 320 to fit the new meta information
        cv2.rectangle(frame, (10, 10), (480, 320), (0, 0, 0), -1) 
        
        status = "DETECTED" if det_msg.is_detected else "LOST"
        status_color = (0, 255, 0) if det_msg.is_detected else (0, 0, 255)
        
        # 1. Timing & Episode
        cv2.putText(frame, f"Episode: {self.episode_count}", (20, 45), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
        
        # 2. Raw SIFT Data
        cv2.putText(frame, f"Status: {status}", (20, 85), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, status_color, 2)
        cv2.putText(frame, f"Good Matches: {det_msg.good_match_count}", (20, 125), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
        cv2.putText(frame, f"Inliers: {det_msg.inlier_count}", (20, 165), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
        
        # 3. Filtered Planner Data
        cv2.putText(frame, f"Filtered Score: {self.latest_accuracy:.2f}", (20, 205), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 200, 50), 2)
        
        planner_state = "SATISFIED" if self.quality_satisfied else "VIOLATED"
        planner_color = (0, 255, 0) if self.quality_satisfied else (0, 0, 255)
        cv2.putText(frame, f"State: {planner_state}", (20, 245), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, planner_color, 2)
        
        cv2.putText(frame, f"Pipeline Cost: {self.pipeline_cost:.2f}", (20, 285), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 100, 255), 2)

        # --- Reconfiguration Flash Alert ---
        # Keeps the alert on screen for 2.0 seconds after the planner triggers a change
        if current_time_s - self.last_reconfig_time < 2.0:
            cv2.rectangle(frame, (10, 340), (480, 400), (0, 200, 255), -1) 
            cv2.putText(frame, "RECONFIGURING PIPELINE...", (30, 380), 
                        cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 0), 3)

        # --- Draw the Bounding Box ---
        if det_msg.is_detected and len(det_msg.bounding_box.points) == 4:
            pts = [[pt.x, pt.y] for pt in det_msg.bounding_box.points]
            pts_array = np.array(pts, np.int32).reshape((-1, 1, 2))
            cv2.polylines(frame, [pts_array], isClosed=True, color=(0, 255, 0), thickness=3, lineType=cv2.LINE_AA)

        # --- Update OpenCV Window ---
        cv2.imshow("Live Target Detection", frame)
        cv2.waitKey(1)

def main(args=None):
    rclpy.init(args=args)
    node = DetectionVisualiserNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()