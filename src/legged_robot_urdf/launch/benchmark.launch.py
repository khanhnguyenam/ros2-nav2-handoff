import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch.conditions import IfCondition
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def fixed_map(context):
    """Activate one read-only map and AMCL, without planners or a second SLAM owner."""
    path = LaunchConfiguration("reference_map").perform(context)
    if not path:
        return []
    if any(
        LaunchConfiguration(key).perform(context).lower() == "true"
        for key in ("nav", "mapping", "simulation")
    ):
        raise ValueError("reference_map is for offline localization only")
    import yaml

    with open(os.path.join(get_package_share_directory("legged_robot_urdf"), "config", "amcl.yaml")) as stream:
        amcl = yaml.safe_load(stream)["amcl"]["ros__parameters"]
    config = LaunchConfiguration("amcl_config").perform(context)
    if config:
        with open(config) as stream:
            amcl.update(yaml.safe_load(stream)["amcl"]["ros__parameters"])
    return [
        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            parameters=[{"use_sim_time": True, "yaml_filename": path}],
            output="screen",
        ),
        Node(package="nav2_amcl", executable="amcl", name="amcl", parameters=[amcl], output="screen"),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="field_manager",
            parameters=[{"use_sim_time": True, "autostart": True, "node_names": ["map_server", "amcl"]}],
            output="screen",
        ),
    ]


def survey_node(context):
    if LaunchConfiguration("field_survey").perform(context).lower() != "true":
        return []
    # Keep the loop search narrower than the distance between adjacent lanes.
    return [
        Node(
            package="slam_toolbox",
            executable="sync_slam_toolbox_node",
            name="slam_toolbox",
            parameters=[
                os.path.join(get_package_share_directory("legged_robot_urdf"), "config", "slam.yaml"),
                os.path.join(get_package_share_directory("legged_robot_urdf"), "config", "survey.yaml"),
            ],
            output="screen",
        )
    ]


def generate_launch_description():
    share = get_package_share_directory("legged_robot_urdf")
    arguments = {
        "estimator": "ekf",
        "fast_lio_diagnostics": "False",
        "ekf_control": "/cmd_vel_safe",
        "lio_config": "",
        "amcl_config": "",
        "lio_output": "imu",
        "simulation": "True",
        "nav": "False",
        "nav_composition": "False",
        "mapping": "False",
        "slam": "True",
        "map": os.path.join(share,"maps","gh02_ground_truth.yaml"),
        "gui": "False",
        "rviz": "False",
        "output_dir": "",
        "gyro_std": "0.005",
        "accel_std": "0.0",
        "seed": "7",
        "x": "2.3395",
        "y": "-8.085",
        "z": "0.98",
        "yaw": "0.0",
    }
    return LaunchDescription(
        [
            *[DeclareLaunchArgument(k, default_value=v) for k, v in arguments.items()],
            DeclareLaunchArgument("field_survey", default_value="False"),
            DeclareLaunchArgument("reference_map", default_value=""),
            OpaqueFunction(function=fixed_map),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(share, "launch", "navigation.launch.py")),
                launch_arguments={
                    **{
                        k: LaunchConfiguration(k)
                        for k in arguments
                        if k not in ("output_dir", "mapping")
                    },
                    "benchmark_inputs": "True",
                }.items(),
            ),
            OpaqueFunction(function=survey_node),
            Node(
                package="slam_toolbox",
                executable="sync_slam_toolbox_node",
                name="slam_toolbox",
                condition=IfCondition(
                    PythonExpression(
                        [
                            "'",
                            LaunchConfiguration("mapping"),
                            "'.lower() == 'true' and '",
                            LaunchConfiguration("nav"),
                            "'.lower() != 'true' and '",
                            LaunchConfiguration("field_survey"),
                            "'.lower() != 'true'",
                        ]
                    )
                ),
                parameters=[
                    os.path.join(get_package_share_directory("legged_robot_urdf"), "config", "slam.yaml"),
                ],
                output="screen",
            ),
            Node(
                package="legged_robot_urdf",
                executable="gazebo_ground_truth",
                condition=IfCondition(LaunchConfiguration("simulation")),
                parameters=[{"use_sim_time": True, "min_period_s": 0.01}],
                output="screen",
            ),
            Node(
                package="legged_robot_urdf",
                executable="benchmark_recorder.py",
                condition=IfCondition(
                    PythonExpression(["'", LaunchConfiguration("output_dir"), "' != ''"])
                ),
                parameters=[{"use_sim_time": True, "output_dir": LaunchConfiguration("output_dir")}],
                output="screen",
            ),
        ]
    )
