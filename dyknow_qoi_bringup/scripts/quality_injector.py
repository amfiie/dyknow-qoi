#!/usr/bin/env python3
"""
Quality injector node for integration testing.

Publishes scripted dyknow_quality_interfaces/Quality messages to
/quality_observations at 2 Hz.  All values are held constant for the
duration of the run, making it easy to simulate "good" or "bad" quality
by setting the `accuracy` launch argument.

Parameters
----------
target_label : str
    Matches the QualitySpec.target_label registered in the manager node.
accuracy : float [0.0–1.0]
    Simulated accuracy mean (e.g. 0.9 = good, 0.1 = bad).
accuracy_stddev : float
    Measurement noise fed into the Kalman filter R matrix.
latency_ms : float
    Simulated latency mean (ms).
throughput_hz : float
    Simulated throughput mean (Hz).

Usage (launch argument)
-----------------------
  accuracy:=0.9   → Scenario A: quality good → skip-replanning fires
  accuracy:=0.1   → Scenario B: quality bad  → persistent failure + switch
"""

import rclpy
from rclpy.node import Node

from dyknow_quality_interfaces.msg import Quality


class QualityInjector(Node):
    def __init__(self):
        super().__init__('quality_injector')

        self.declare_parameter('target_label',    'echo_output')
        self.declare_parameter('accuracy',        0.9)
        self.declare_parameter('accuracy_stddev', 0.05)
        self.declare_parameter('latency_ms',      5.0)
        self.declare_parameter('throughput_hz',   10.0)

        self.pub_ = self.create_publisher(Quality, '/quality_observations', 10)
        self.timer_ = self.create_timer(0.5, self.publish_quality)  # 2 Hz

        self.get_logger().info(
            'QualityInjector: target=%s accuracy=%.2f',
            self.get_parameter('target_label').value,
            self.get_parameter('accuracy').value,
        )

    def publish_quality(self):
        msg = Quality()
        msg.stamp           = self.get_clock().now().to_msg()
        msg.target_label    = self.get_parameter('target_label').value
        msg.accuracy_mean   = float(self.get_parameter('accuracy').value)
        msg.accuracy_stddev = float(self.get_parameter('accuracy_stddev').value)
        msg.latency_mean_ms    = float(self.get_parameter('latency_ms').value)
        msg.latency_stddev_ms  = 0.5
        msg.throughput_mean_hz = float(self.get_parameter('throughput_hz').value)
        msg.throughput_stddev_hz = 0.2
        self.pub_.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = QualityInjector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
