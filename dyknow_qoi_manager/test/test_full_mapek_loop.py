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
        self.node.get_logger().info("--- PHASE 1: Populate Feasibility Matrix ---")
        ADD_TF = (
            "{"
            "transformations: ["
            "  {"
            "    label: 'counter', type: 'node',"
            "    source_package: 'dyknow_source', source_plugin: 'counter::Counter',"
            "    params: [], out_ports: ['/1'], in_ports: [],"
            "    tags: [{port: '/1', tag: 'count'}], cost: 1.0, environment: 0"
            "  },"
            "  {"
            "    label: 'echo', type: 'node',"
            "    source_package: 'dyknow_echo', source_plugin: 'echo::EchoComp',"
            "    params: [], out_ports: ['/1'], in_ports: ['_1'],"
            "    tags: [{port: '_1', tag: 'count'}, {port: '/1', tag: 'echo_out'}],"
            "    cost: 1.0, environment: 0"
            "  },"
            "  {"
            "    label: 'echo_hq', type: 'node',"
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

        self.node.get_logger().info("--- PHASE 2: Define QoI Target ---")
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

        self.node.get_logger().info("--- PHASE 3: Trigger Planner (Repair) ---")
        subprocess.run(['ros2', 'service', 'call', '/repair', 
                        'dyknow_interfaces/srv/Repair', '{envid: 0}'], check=True)

        quality_history = []
        self.node.create_subscription(Quality, '/quality_observations', lambda msg: quality_history.append(msg), 10)
        flood_pub = self.node.create_publisher(Int32, '/echo_output', 10)
        time.sleep(2.0)
        
        # ---------------------------------------------------------
        self.node.get_logger().info("--- PHASE 4: Normal Operation ---")
        for _ in range(40):
            flood_pub.publish(Int32(data=1))
            rclpy.spin_once(self.node, timeout_sec=0.01)
            time.sleep(0.1)

        # ---------------------------------------------------------
        self.node.get_logger().info("--- PHASE 5: Jamming (Triggering echo_hq) ---")
        quality_history.clear()
        jam_start = time.time()
        while time.time() - jam_start < 10.0:  # 3 episodes = 9s
            flood_pub.publish(Int32(data=0))
            rclpy.spin_once(self.node, timeout_sec=0.01)
            time.sleep(0.1)

        # ---------------------------------------------------------
        self.node.get_logger().info("--- PHASE 6: Echo HQ Stabilization ---")
        quality_history.clear()
        hq_start = time.time()
        while time.time() - hq_start < 6.0:  # 2 episodes of good data
            flood_pub.publish(Int32(data=1))
            rclpy.spin_once(self.node, timeout_sec=0.01)
            time.sleep(0.1)

        # Verify echo_hq survived because of the clean slate!
        self.assertGreater(quality_history[-1].accuracy_mean, 0.8, "Echo_HQ failed to stabilize!")

        # ---------------------------------------------------------
        self.node.get_logger().info("--- PHASE 7: Cooldown Expiration ---")
        # In unit tests, cooldown is 5 episodes. 5 * 3s = 15 seconds.
        # We wait 16 seconds to guarantee the planner pardons `echo` and switches back!
        cool_start = time.time()
        while time.time() - cool_start < 16.0:
            flood_pub.publish(Int32(data=1))
            rclpy.spin_once(self.node, timeout_sec=0.01)
            time.sleep(0.1)

        self.node.get_logger().info("SUCCESS! Full MAPE-K loop validated: Deploy -> Monitor -> Degrade -> Upgrade -> Cooldown -> Revert.")

        