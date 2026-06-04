#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from dyknow_qoi_interfaces.msg import TargetDetection
from dyknow_qoi_interfaces.msg import Quality

import cv2
import numpy as np
from cv_bridge import CvBridge, CvBridgeError
import message_filters

class DetectionVisualiserNode(Node):
    def __init__(self):
        super().__init__('detection_visualiser_node')
        
        self.bridge = CvBridge()
        
        # Asynchronously store the latest quality observation so the video doesn't lag!
        self.latest_accuracy = 0.0

        # 1. Initialize message_filters subscribers for the fast video pipeline
        self.image_sub = message_filters.Subscriber(self, Image, 'image_raw', qos_profile=10)
        self.detection_sub = message_filters.Subscriber(self, TargetDetection, 'target_detection', qos_profile=10)

        # 2. Use a standard ROS 2 subscriber for the QoI Monitor (Decoupled from the video sync!)
        self.create_subscription(Quality, 'quality_observations', self.quality_callback, 10)

        # 3. Synchronize ONLY the image and detection
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [self.image_sub, self.detection_sub], queue_size=10, slop=0.1)
        self.sync.registerCallback(self.sync_callback)

        self.start_time = self.get_clock().now()
        
        self.get_logger().info('Detection Visualiser (OpenCV) Initialized.')

    def quality_callback(self, msg: Quality):
        # Update the variable in the background whenever the monitor publishes
        if msg.target_label == 'target_detection':
            self.latest_accuracy = msg.accuracy_mean

    def sync_callback(self, img_msg: Image, det_msg: TargetDetection):
        elapsed_s = (self.get_clock().now() - self.start_time).nanoseconds / 1e9

        # Convert ROS Image to OpenCV image (BGR)
        try:
            frame = self.bridge.imgmsg_to_cv2(img_msg, "bgr8")
        except CvBridgeError as e:
            self.get_logger().error(f"cv_bridge exception: {e}")
            return

        # --- Draw the UI Overlay ---
        cv2.rectangle(frame, (10, 10), (450, 180), (0, 0, 0), -1) # Made box slightly taller/wider
        
        status = "DETECTED" if det_msg.is_detected else "LOST"
        status_color = (0, 255, 0) if det_msg.is_detected else (0, 0, 255)
        
        cv2.putText(frame, f"Time: {int(elapsed_s)-18}s", (20, 45), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
        cv2.putText(frame, f"Status: {status}", (20, 85), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, status_color, 2)
        cv2.putText(frame, f"Good Matches: {det_msg.good_match_count}", (20, 125), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
        cv2.putText(frame, f"Inliers: {det_msg.inlier_count}", (20, 165), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
        
        # Use the asynchronously updated accuracy score (moved to Y:165 to prevent overlap)
        cv2.putText(frame, f"Confidence Score: {self.latest_accuracy:.2f}", (20, 205), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)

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