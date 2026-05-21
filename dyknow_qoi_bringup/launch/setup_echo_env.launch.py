"""
Timed service calls to populate DyKnow Environment 0 for the echo test.

Python is used here only because XML launch has no mechanism for sequencing
ExecuteProcess actions with delays.  All DyKnow topology is expressed as
data passed to the standard dyknow_interfaces services — there is no custom
Python logic.

Sequence
--------
t+3s  add_transformation   register counter::Counter and echo::EchoComp
                           in the FeasibilityMatrix for Environment 0
t+5s  add_target           declare the goal: keep tag 'echo_out' alive on
                           topic /echo_output in Environment 0
t+7s  repair               set env.repair=true → triggers processRepairs()
                           → RHO planner runs → Change spawns counter+echo
                           → ComponentManager loads the two components
                           → manager configures their topics
"""

from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction

# ── Transformation definitions ────────────────────────────────────────────────
#
# counter::Counter
#   No inputs.  Publishes std_msgs/Int32 at 1 Hz on auto-channel '/1'.
#   Tag 'count' on port '/1' is used by the planner to match it to echo's input.
#
# echo::EchoComp
#   Subscribes on auto-channel '_1' (tagged 'count' → matches counter output).
#   Publishes on auto-channel '/1' (tagged 'echo_out' → satisfies the target).
#
# cost: 1 for both — the planner will happily select both to satisfy the target.
ADD_TF = (
    "{"
    "transformations: ["
    "  {"
    "    label: 'counter',"
    "    type: 'node',"
    "    source_package: 'dyknow_source',"
    "    source_plugin: 'counter::Counter',"
    "    params: [],"
    "    out_ports: ['/1'],"
    "    in_ports: [],"
    "    tags: [{port: '/1', tag: 'count'}],"
    "    cost: 1,"
    "    environment: 0"
    "  },"
    "  {"
    "    label: 'echo',"
    "    type: 'node',"
    "    source_package: 'dyknow_echo',"
    "    source_plugin: 'echo::EchoComp',"
    "    params: [],"
    "    out_ports: ['/1'],"
    "    in_ports: ['_1'],"
    "    tags: [{port: '_1', tag: 'count'}, {port: '/1', tag: 'echo_out'}],"
    "    cost: 1,"
    "    environment: 0"
    "  }"
    "],"
    "envid: 0"
    "}"
)

# ── Target definition ─────────────────────────────────────────────────────────
#
# Ask the manager to keep a stream tagged 'echo_out' alive.
# The planner matches this tag against transformation output port tags,
# finds echo::EchoComp, and traces back to counter::Counter as its source.
ADD_TARGET = (
    "{"
    "targets: [{label: 'echo_output', tag: 'echo_out', topic: '/echo_output', environment: 0}],"
    "envid: 0"
    "}"
)

# ── Repair request ────────────────────────────────────────────────────────────
#
# Sets env.repair = true.  The manager's spin loop calls processRepairs()
# which delegates to ConfigurationManagerExtended::processRepairs() → RHO planner.
REPAIR = "{envid: 0}"


def generate_launch_description():
    return LaunchDescription([
        # 3 s: give manager_node time to fully initialise its services
        TimerAction(period=3.0, actions=[
            ExecuteProcess(
                cmd=[
                    "ros2", "service", "call",
                    "/add_transformation",
                    "dyknow_interfaces/srv/AddTransformation",
                    ADD_TF,
                ],
                output="screen",
            ),
        ]),

        # 5 s: transformations are applied asynchronously via the change queue;
        # wait an extra 2 s before registering the target
        TimerAction(period=5.0, actions=[
            ExecuteProcess(
                cmd=[
                    "ros2", "service", "call",
                    "/add_target",
                    "dyknow_interfaces/srv/AddTarget",
                    ADD_TARGET,
                ],
                output="screen",
            ),
        ]),

        # 7 s: trigger the planner
        TimerAction(period=7.0, actions=[
            ExecuteProcess(
                cmd=[
                    "ros2", "service", "call",
                    "/repair",
                    "dyknow_interfaces/srv/Repair",
                    REPAIR,
                ],
                output="screen",
            ),
        ]),
    ])
