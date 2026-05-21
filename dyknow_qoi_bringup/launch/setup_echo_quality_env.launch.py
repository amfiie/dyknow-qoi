"""
Timed service calls to populate DyKnow Environment 0 for the quality test.

Extends setup_echo_env.launch.py by adding a third transformation spec:
  echo_hq — same plugin as echo (echo::EchoComp) but with cost=2 and
             different label.  Tagged with 'echo_out' on the output port,
             so the planner sees TWO pipelines that can satisfy the target.

The legacy planner always picks the cheapest first (echo, cost=1).
After a persistent quality failure the RHO planner marks 'echo' degraded
and Strategy A forces selection of 'echo_hq' (cost=2).

Sequence
--------
t+3s  add_transformation   register counter, echo, and echo_hq
t+5s  add_target           declare target: tag 'echo_out' on topic /echo_output
t+7s  repair               set env.repair=true → first planning episode
"""

from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction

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
    "  },"
    "  {"
    "    label: 'echo_hq',"
    "    type: 'node',"
    "    source_package: 'dyknow_echo',"
    "    source_plugin: 'echo::EchoComp',"
    "    params: [],"
    "    out_ports: ['/1'],"
    "    in_ports: ['_1'],"
    "    tags: [{port: '_1', tag: 'count'}, {port: '/1', tag: 'echo_out'}],"
    "    cost: 2,"
    "    environment: 0"
    "  }"
    "],"
    "envid: 0"
    "}"
)

ADD_TARGET = (
    "{"
    "targets: [{label: 'echo_output', tag: 'echo_out', topic: '/echo_output', environment: 0}],"
    "envid: 0"
    "}"
)

REPAIR = "{envid: 0}"


def generate_launch_description():
    return LaunchDescription([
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
