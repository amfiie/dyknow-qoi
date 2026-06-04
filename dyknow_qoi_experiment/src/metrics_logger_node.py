#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from dyknow_qoi_interfaces.msg import Quality, TargetDetection, EpisodeMeta
from rcl_interfaces.msg import Log
import json
import csv
import os
import sys
import numpy as np

class MetricsLoggerNode(Node):
    def __init__(self):
        super().__init__('metrics_logger_node')
        
        # --- ROS 2 Parameter for the Folder Name ---
        self.declare_parameter('run_folder', 'default_run')
        run_folder = self.get_parameter('run_folder').get_parameter_value().string_value
        
        # 1. State Variables for KPIs
        self.total_observations = 0
        self.satisfied_observations = 0
        self.total_reconfigs = 0
        self.unnecessary_reconfigs = 0
        
        self.violation_start_time = None
        self.recovery_times = []
        self.plan_times = []
        self.current_cost = 0.0
        self.cost_samples = []

        self.iou_samples = []
        self.latest_iou = 0.0
        
        self.latest_accuracy = 0.0
        self.accuracy_samples = []

        # 2. File Setup
        self.results_dir = os.path.expanduser(f'~/ros2/dyknow_qoi_ws/results/{run_folder}')
        os.makedirs(self.results_dir, exist_ok=True)
        
        self.csv_path = os.path.join(self.results_dir, 'timeseries_data.csv')
        self.csv_file = open(self.csv_path, 'w', newline='')
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow(['Episode', 'Accuracy', 'IoU', 'Satisfied', 'Current_Cost', 'Reconfigured'])

        self.episode_count = -1
        self.is_saved = False # Guard to prevent double-saving

        # 3. Subscribers (No TimeSynchronizer needed, we use Event-Driven tracking)
        self.create_subscription(Quality, '/quality_observations', self.quality_callback, 10)
        self.create_subscription(TargetDetection, '/target_detection', self.detection_callback, 10)
        
        # This subscriber now acts as our main "Tick"
        self.create_subscription(EpisodeMeta, '/episode_meta', self.episode_meta_callback, 10)
        
        self.get_logger().info(f"Metrics Logger Initialized (Synchronous). Saving data to: {self.results_dir}")

    # --- High Frequency Background Updaters ---
    def detection_callback(self, msg: TargetDetection):
        self.latest_iou = msg.iou
        self.iou_samples.append(msg.iou)

    def quality_callback(self, msg: Quality):
        if msg.target_label != 'target_detection':
            return

        self.total_observations += 1
        self.latest_accuracy = msg.accuracy_mean if not np.isnan(msg.accuracy_mean) else 0.0
        self.accuracy_samples.append(self.latest_accuracy)

    # --- The Main "Episode Tick" Logic ---
    def episode_meta_callback(self, msg: EpisodeMeta):
        self.episode_count = msg.episode_count
        current_time = self.get_clock().now().nanoseconds / 1e9

        # 1. Process KPIs based on the Episode's status
        if not msg.quality_satisfied:
            if self.violation_start_time is None:
                self.violation_start_time = current_time
        else:
            self.satisfied_observations += 1
            # If we were previously in a violation, log the recovery time
            if self.violation_start_time is not None:
                recovery_duration = current_time - self.violation_start_time
                self.recovery_times.append(recovery_duration)
                self.violation_start_time = None

        if msg.new_topology:
            self.total_reconfigs += 1
            if msg.quality_satisfied:
                self.unnecessary_reconfigs += 1 

        # Assuming your message fields match your previous struct layout
        try:
            self.current_cost = msg.spawn_labour_cost + msg.ongoing_upkeep_cost
        except AttributeError:
            # Fallback if you used the older naming convention
            self.current_cost = getattr(msg, 'labour_cost', 0.0) + getattr(msg, 'upkeep_cost', 0.0)

        self.cost_samples.append(self.current_cost)
        self.plan_times.append(msg.planning_duration_ms)

        # 2. Write the synchronized snapshot to CSV
        self.csv_writer.writerow([
            self.episode_count, 
            round(self.latest_accuracy, 3),
            round(self.latest_iou, 3),
            1 if msg.quality_satisfied else 0, 
            self.current_cost, 
            1 if msg.new_topology else 0
        ])

        # 3. Check Auto-Shutdown condition
        if self.episode_count >= 70:
            self.get_logger().info("Experiment completed (70 episodes). Auto-terminating system...")
            if not self.is_saved:
                self.save_summary()
                self.csv_file.close()
                self.is_saved = True
            
            # Kills this python process safely
            sys.exit(0)

    # --- Summary Generation ---
    def save_summary(self):
        qsr = (self.satisfied_observations / self.episode_count) if self.episode_count > 0 else 0.0
        urr = (self.unnecessary_reconfigs / self.total_reconfigs) if self.total_reconfigs > 0 else 0.0
        mttr = (sum(self.recovery_times) / len(self.recovery_times)) if self.recovery_times else 0.0
        mean_t_plan = (sum(self.plan_times) / len(self.plan_times)) if self.plan_times else 0.0
        mean_cost = (sum(self.cost_samples) / len(self.cost_samples)) if self.cost_samples else 0.0
        mean_iou = (sum(self.iou_samples) / len(self.iou_samples)) if self.iou_samples else 0.0
        mean_acc = (sum(self.accuracy_samples) / len(self.accuracy_samples)) if self.accuracy_samples else 0.0

        summary = {
            "Total_Episodes_Tracked": self.episode_count,
            "Total_Reconfigs": self.total_reconfigs,
            "QSR_Quality_Satisfaction_Rate": round(qsr, 4),
            "URR_Unnecessary_Reconfig_Rate": round(urr, 4),
            "MTTR_Mean_Time_To_Recovery_s": round(mttr, 4),
            "Tplan_Mean_Planning_Duration_ms": round(mean_t_plan, 6),
            "C_Mean_Pipeline_Cost": round(mean_cost, 2),
            "IoU_Mean": round(mean_iou, 2),
            "Acc_Mean": round(mean_acc, 2),
        }

        json_path = os.path.join(self.results_dir, 'kpi_summary.json')
        with open(json_path, 'w') as f:
            json.dump(summary, f, indent=4)
            
        self.get_logger().info("\n====================================")
        self.get_logger().info(f" METRICS SAVED TO {self.results_dir} ")
        self.get_logger().info("====================================")


def main(args=None):
    rclpy.init(args=args)
    node = MetricsLoggerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if not node.is_saved:
            node.save_summary()
            node.csv_file.close()
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()