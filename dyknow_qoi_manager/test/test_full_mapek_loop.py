import time
import subprocess
import unittest

import pytest
import rclpy
import launch
import launch_testing
import launch_testing.actions
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
from std_msgs.msg import Int32

from dyknow_qoi_interfaces.msg import Quality


@pytest.mark.launch_test
def generate_test_description():
    xml_path = get_package_share_directory('dyknow_qoi_manager') + \
        '/test/test_full_mapek.launch.xml'
    return launch.LaunchDescription([
        IncludeLaunchDescription(AnyLaunchDescriptionSource(xml_path)),
        launch_testing.actions.ReadyToTest()
    ])


class TestFullMapekLoop(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('mapek_integration_test')

    def test_pipeline(self):
        self.node.get_logger().info(3*"\n"+"--- PHASE 1: Populate Feasibility Matrix ---\n")
        ADD_TF = (
            "{"
            "transformations: ["
            "  {"
            "    label: 'counter', type: 'source',"
            "    source_package: 'dyknow_source', source_plugin: 'counter::Counter',"
            "    params: [], out_ports: ['/1'], in_ports: [],"
            "    tags: [{port: '/1', tag: 'count'}], cost: 1.0, environment: 0"
            "  },"
            "  {"
            "    label: 'echo', type: 'sink',"
            "    source_package: 'dyknow_echo', source_plugin: 'echo::EchoComp',"
            "    params: [], out_ports: ['/1'], in_ports: ['_1'],"
            "    tags: [{port: '_1', tag: 'count'}, {port: '/1', tag: 'echo_out'}],"
            "    cost: 1.0, environment: 0"
            "  },"
            "  {"
            "    label: 'echo_hq', type: 'sink',"
            "    source_package: 'dyknow_echo', source_plugin: 'echo::EchoComp',"
            "    params: [], out_ports: ['/1'], in_ports: ['_1'],"
            "    tags: [{port: '_1', tag: 'count'}, {port: '/1', tag: 'echo_out'}],"
            "    cost: 2.0, environment: 0"
            "  }"
            "],"
            "envid: 0"
            "}"
        )
        subprocess.run(['ros2', 'service', 'call', '/add_transformation', 
                        'dyknow_interfaces/srv/AddTransformation', ADD_TF], check=True)

        self.node.get_logger().info(3*"\n"+"--- PHASE 2: Define QoI Target ---\n")
        ADD_QOI = (
            "{"
            "qoi_targets: ["
            "  {"
            "    target: {label: 'echo_output', tag: 'echo_out', topic: '/echo_output', environment: 0},"
            "    min_accuracy: 0.8,"
            "    max_latency_ms: 9999.0,"
            "    min_throughput_hz: 0.1,"
            "    extractor_type: 'PassthroughInt32Bridge'"
            "  }"
            "],"
            "envid: 0"
            "}"
        )
        subprocess.run(['ros2', 'service', 'call', '/add_qoi_target', 
                        'dyknow_qoi_interfaces/srv/AddQoITarget', ADD_QOI], check=True)

        self.node.get_logger().info(3*"\n"+"--- PHASE 3: Trigger Planner (Repair) ---\n")
        subprocess.run(['ros2', 'service', 'call', '/repair', 
                        'dyknow_interfaces/srv/Repair', '{envid: 0}'], check=True)

        # ── The State Machine Simulator ──
        flood_pub = self.node.create_publisher(Int32, '/echo_output', 10)

        self.node.get_logger().info(3*"\n"+"--- PHASE 4: Normal Operation (Echo is Stable) ---\n")
        for _ in range(30): 
            flood_pub.publish(Int32(data=1))
            rclpy.spin_once(self.node, timeout_sec=0.01)
            time.sleep(0.1)

        self.node.get_logger().info(3*"\n"+"--- PHASE 5: Jamming (Echo Fails -> Swap to Echo_HQ) ---\n")
        for _ in range(30): 
            flood_pub.publish(Int32(data=0))
            rclpy.spin_once(self.node, timeout_sec=0.01)
            time.sleep(0.1)

        self.node.get_logger().info(3*"\n"+"--- PHASE 6: HQ Stabilization (Echo_HQ Resists Jamming) ---\n")
        # Ensure Echo_HQ succeeds so the system stabilizes!
        for _ in range(20): 
            flood_pub.publish(Int32(data=1))
            rclpy.spin_once(self.node, timeout_sec=0.01)
            time.sleep(0.1)

        self.node.get_logger().info(3*"\n"+"--- PHASE 7: Cooldown Expiration & Revert ---\n")
        # Echo finishes its cooldown and we swap back to save cost!
        for _ in range(60): 
            flood_pub.publish(Int32(data=1))
            rclpy.spin_once(self.node, timeout_sec=0.01)
            time.sleep(0.1)

        self.node.get_logger().info(3*"\n"+"--- SUCCESS! Simulation complete. ---\n")
        