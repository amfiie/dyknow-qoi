#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from dyknow_qoi_interfaces.msg import Quality, TargetDetection
from rcl_interfaces.msg import Log
import json
import csv
import os
import re
import sys
import numpy as np

class MetricsLoggerNode(Node):
    def __init__(self):
        super().__init__('metrics_logger_node')
        
        # --- NEW: ROS 2 Parameter for the Folder Name ---
        self.declare_parameter('run_folder', 'default_run')
        run_folder = self.get_parameter('run_folder').get_parameter_value().string_value
        
        # 1. State Variables for KPIs
        self.q_spec_accuracy = 0.8
        
        self.total_observations = 0
        self.satisfied_observations = 0
        self.total_reconfigs = 0
        self.unnecessary_reconfigs = 0
        
        self.is_satisfied = True
        self.violation_start_time = None
        self.recovery_times = []
        self.plan_times = []
        self.current_cost = 0.0
        self.cost_samples = []

        self.iou_samples = []
        self.latest_iou = 0.0

        # 2. File Setup (Using the Parameterized Folder!)
        self.results_dir = os.path.expanduser(f'~/ros2/dyknow_qoi_ws/results/{run_folder}')
        os.makedirs(self.results_dir, exist_ok=True)
        
        self.csv_path = os.path.join(self.results_dir, 'timeseries_data.csv')
        self.csv_file = open(self.csv_path, 'w', newline='')
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow(['Time_s', 'Accuracy', 'IoU', 'Satisfied', 'Current_Cost', 'Reconfigured'])

        self.start_time = None
        self.is_saved = False # Guard to prevent double-saving

        # 3. Subscribers
        self.create_subscription(Quality, '/quality_observations', self.quality_callback, 10)
        self.create_subscription(TargetDetection, '/target_detection', self.detection_callback, 10)
        self.create_subscription(Log, '/rosout', self.rosout_callback, 100)
        
        # 4. 1Hz Timer
        self.create_timer(1.0, self.timer_callback)
        self.reconfig_flag_this_second = False
        
        self.latest_accuracy = 0.0
        self.accuracy_samples = []

        self.get_logger().info(f"Metrics Logger Initialized. Saving data to: {self.results_dir}")

    def detection_callback(self, msg: TargetDetection):
        self.latest_iou = msg.iou
        self.iou_samples.append(msg.iou)

    def quality_callback(self, msg: Quality):
        if msg.target_label != 'target_detection':
            return
            
        if self.start_time is None:
            self.start_time = self.get_clock().now()

        self.total_observations += 1
        self.latest_accuracy = msg.accuracy_mean if not np.isnan(msg.accuracy_mean) else 0.0
        self.accuracy_samples.append(self.latest_accuracy)
        current_time = self.get_clock().now().nanoseconds / 1e9

        if self.latest_accuracy >= self.q_spec_accuracy:
            self.satisfied_observations += 1
            self.is_satisfied = True
            
            if self.violation_start_time is not None:
                recovery_duration = current_time - self.violation_start_time
                self.recovery_times.append(recovery_duration)
                self.violation_start_time = None
        else:
            self.is_satisfied = False
            if self.violation_start_time is None:
                self.violation_start_time = current_time


    # !!! OBS: Should definitely analyse the real cost and time, not from logs !!!
    def rosout_callback(self, msg: Log):
        if msg.name != "manager_node":
            return
            
        text = msg.msg
        
        if "[Planner | BFS] Optimal configuration found" in text:
            try:
                cost_str = re.search(r"Cost: ([\d\.]+)", text).group(1)
                time_str = re.search(r"Time: ([\d\.]+)", text).group(1)
                self.current_cost = float(cost_str)
                self.plan_times.append(float(time_str))
            except Exception:
                pass
                
        if "Applied Change:" in text:
            self.total_reconfigs += 1
            self.reconfig_flag_this_second = True
            if self.is_satisfied:
                self.unnecessary_reconfigs += 1

    def timer_callback(self):
        if self.start_time is not None:
            elapsed_s = (self.get_clock().now() - self.start_time).nanoseconds / 1e9
            
            self.cost_samples.append(self.current_cost)
            
            self.csv_writer.writerow([
                round(elapsed_s, 2), 
                round(self.latest_accuracy, 3),
                round(self.latest_iou, 3),
                1 if self.is_satisfied else 0, 
                self.current_cost, 
                1 if self.reconfig_flag_this_second else 0
            ])
            self.reconfig_flag_this_second = False

            # --- NEW: Auto-Shutdown Logic ---
            if elapsed_s >= 90.0:
                self.get_logger().info("Experiment completed (90 seconds). Auto-terminating system...")
                if not self.is_saved:
                    self.save_summary()
                    self.csv_file.close()
                    self.is_saved = True
                # Kills this python process safely
                sys.exit(0)

    def save_summary(self):
        qsr = (self.satisfied_observations / self.total_observations) if self.total_observations > 0 else 0.0
        urr = (self.unnecessary_reconfigs / self.total_reconfigs) if self.total_reconfigs > 0 else 0.0
        mttr = (sum(self.recovery_times) / len(self.recovery_times)) if self.recovery_times else 0.0
        mean_t_plan = (sum(self.plan_times) / len(self.plan_times)) if self.plan_times else 0.0
        mean_cost = (sum(self.cost_samples) / len(self.cost_samples)) if self.cost_samples else 0.0
        mean_iou = (sum(self.iou_samples) / len(self.iou_samples)) if self.iou_samples else 0.0
        mean_acc = (sum(self.accuracy_samples) / len(self.accuracy_samples)) if self.accuracy_samples else 0.0


        summary = {
            "Total_Observations": self.total_observations,
            "Total_Reconfigs": self.total_reconfigs,
            "QSR_Quality_Satisfaction_Rate": round(qsr, 4),
            "URR_Unnecessary_Reconfig_Rate": round(urr, 4),
            "MTTR_Mean_Time_To_Recovery_s": round(mttr, 4),
            "Tplan_Mean_Planning_Time_s": round(mean_t_plan, 6),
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
