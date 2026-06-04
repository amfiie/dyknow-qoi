from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction

ADD_TF = (
    "{"
    "transformations: ["
    "  {"
    "    label: 'camera_source',"
    "    type: 'node',"
    "    source_package: 'dyknow_qoi_experiment',"
    "    source_plugin: 'dyknow_qoi_experiment::CameraSource',"
    "    params: [],"
    "    out_ports: ['/1'],"
    "    in_ports: [],"
    "    tags: [{port: '/1', tag: 'image_raw'}],"
    "    cost: 1.5,"
    "    upkeep: 0.15,"
    "    is_protected: true,"
    "    environment: 0"
    "  },"
    "  {"
    "    label: 'filter_none_sink',"
    "    type: 'node',"
    "    source_package: 'dyknow_qoi_experiment',"
    "    source_plugin: 'dyknow_qoi_experiment::ImageFilterSink',"
    "    params: ["
    "       {name: 'filter_type', value: 'none', type: 'str'}"
    "    ],"
    "    out_ports: ['/1'],"
    "    in_ports: ['_1'],"
    "    tags: ["
    "       {port: '_1', tag: 'image_raw'}, "
    "       {port: '/1', tag: 'image_filtered'}"
    "    ],"
    "    cost: 0.0,"
    "    upkeep: 0.0,"
    "    is_protected: false,"
    "    environment: 0"
    "  },"
    "  {"
    "    label: 'filter_clahe_sink',"
    "    type: 'node',"
    "    source_package: 'dyknow_qoi_experiment',"
    "    source_plugin: 'dyknow_qoi_experiment::ImageFilterSink',"
    "    params: ["
    "       {name: 'filter_type', value: 'clahe', type: 'str'}"
    "    ],"
    "    out_ports: ['/1'],"
    "    in_ports: ['_1'],"
    "    tags: ["
    "       {port: '_1', tag: 'image_raw'}, "
    "       {port: '/1', tag: 'image_filtered'}"
    "    ],"
    "    cost: 0.8,"
    "    upkeep: 0.6,"
    "    is_protected: false,"
    "    environment: 0"
    "  },"
    "  {"
    "    label: 'sift_matcher_sink',"
    "    type: 'node',"
    "    source_package: 'dyknow_qoi_experiment',"
    "    source_plugin: 'dyknow_qoi_experiment::SiftMatcherSink',"
    "    params: [],"
    "    out_ports: ['/1'],"
    "    in_ports: ['_1'],"
    "    tags: ["
    "       {port: '_1', tag: 'image_filtered'}, "
    "       {port: '/1', tag: 'target_detection'}"
    "    ],"
    "    cost: 0.9,"
    "    upkeep: 1.0,"
    "    is_protected: true,"
    "    environment: 0"
    "  }"
    "],"
    "envid: 0"
    "}"
)

ADD_QOI_TARGET = (
    "{"
    "qoi_targets: ["
    "   {"
    "       target: {label: 'target_detection', tag: 'target_detection', topic: '/target_detection', environment: 0},"
    "       min_accuracy: 0.50, max_accuracy: 1.0,"
    "       extractor_type: 'InliersExtractorBridge'"
    "   }"
    "],"
    "envid: 0"
    "}"
)

ADD_TARGET = (
    "{"
    "targets: [{label: 'image_raw', tag: 'image_raw', topic: '/image_raw', environment: 0}],"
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
            )
        ]),
        TimerAction(period=5.0, actions=[
            ExecuteProcess(
                cmd=[
                    "ros2", "service", "call",
                    "/add_qoi_target",
                    "dyknow_qoi_interfaces/srv/AddQoITarget",
                    ADD_QOI_TARGET,
                ],
                output="screen",    
            )
        ]),
        TimerAction(period=10.0, actions=[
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
        TimerAction(period=15.0, actions=[
            ExecuteProcess(
                cmd=[
                    "ros2", "service", "call",
                    "/start_planning",
                    "dyknow_interfaces/srv/Repair",
                    REPAIR,
                ],
                output="screen",
            ),
        ]),
    ])
