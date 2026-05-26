#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from dyknow_qoi_interfaces.msg import TargetDetection

import cv2
import numpy as np
from cv_bridge import CvBridge, CvBridgeError
import message_filters

# Import matplotlib
import matplotlib.pyplot as plt

class DetectionVisualiserNode(Node):
    def __init__(self):
        super().__init__('detection_visualiser_node')
        
        self.bridge = CvBridge()

        # 1. Initialize message_filters subscribers
        self.image_sub = message_filters.Subscriber(self, Image, 'image_raw')
        self.detection_sub = message_filters.Subscriber(self, TargetDetection, 'target_detection')

        # 2. Synchronize the topics
        self.sync = message_filters.TimeSynchronizer(
            [self.image_sub, self.detection_sub], 1000)
        self.sync.registerCallback(self.sync_callback)
        
        self.get_logger().info('Detection Visualiser (Matplotlib) Initialized.')

        # 3. Setup Matplotlib Interactive Mode
        plt.ion() # Turn on interactive mode (non-blocking)
        self.fig, self.ax = plt.subplots(figsize=(8, 6))
        self.ax.set_title("Live Target Detection")
        self.ax.axis('off') # Hide axes for cleaner video view
        self.im_plot = None # We will store the image handle here

    def sync_callback(self, img_msg: Image, det_msg: TargetDetection):
        # Convert ROS Image to OpenCV image (BGR)
        try:
            frame = self.bridge.imgmsg_to_cv2(img_msg, "bgr8")
        except CvBridgeError as e:
            self.get_logger().error(f"cv_bridge exception: {e}")
            return

        # --- Draw the UI Overlay (Using CV2 is much faster than Matplotlib patches) ---
        cv2.rectangle(frame, (10, 10), (350, 140), (0, 0, 0), -1)
        
        status = "DETECTED" if det_msg.is_detected else "LOST"
        status_color = (0, 255, 0) if det_msg.is_detected else (0, 0, 255)
        
        cv2.putText(frame, f"Status: {status}", (20, 45), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, status_color, 2)
        cv2.putText(frame, f"Good Matches: {det_msg.good_match_count}", (20, 85), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
        cv2.putText(frame, f"Inliers: {det_msg.inlier_count}", (20, 125), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)

        # --- Draw the Bounding Box ---
        if det_msg.is_detected and len(det_msg.bounding_box.points) == 4:
            pts = [[pt.x, pt.y] for pt in det_msg.bounding_box.points]
            pts_array = np.array(pts, np.int32).reshape((-1, 1, 2))
            cv2.polylines(frame, [pts_array], isClosed=True, color=(0, 255, 0), thickness=3, lineType=cv2.LINE_AA)

        # --- Update Matplotlib Window ---
        # CRITICAL: Matplotlib expects RGB, but OpenCV uses BGR. We must convert it.
        frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)

        if self.im_plot is None:
            # First frame: initialize the plot
            self.im_plot = self.ax.imshow(frame_rgb)
        else:
            # Subsequent frames: just update the data (much faster than redrawing)
            self.im_plot.set_data(frame_rgb)

        # Flush the GUI events so the window actually updates
        self.fig.canvas.flush_events()
        # A tiny pause is sometimes required by matplotlib backends to render
        plt.pause(0.001)


def main(args=None):
    rclpy.init(args=args)
    node = DetectionVisualiserNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Close the plot cleanly on shutdown
        plt.ioff() 
        plt.close('all')
        
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
