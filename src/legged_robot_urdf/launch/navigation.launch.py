from pathlib import Path
import atexit
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_nav2(context):
    if LaunchConfiguration('nav').perform(context).lower() != 'true':
        return []
    nav2_share = get_package_share_directory('nav2_bringup')
    config_dir = Path(get_package_share_directory('legged_robot_urdf')) / 'config'
    params = {}
    for name in ('nav2.yaml', 'amcl.yaml', 'slam.yaml'):
        params.update(yaml.safe_load((config_dir / name).read_text()))
    params['controller_server']['ros__parameters']['FollowPath']['tracking'] = (
        LaunchConfiguration('tracking').perform(context))
    bt = params['bt_navigator']['ros__parameters']
    for key in ('default_nav_to_pose_bt_xml', 'default_nav_through_poses_bt_xml'):
        bt[key] = str(config_dir / bt[key])
    amcl_config = LaunchConfiguration('amcl_config').perform(context)
    if amcl_config:
        with open(amcl_config, encoding='utf-8') as stream:
            params['amcl']['ros__parameters'].update(yaml.safe_load(stream)['amcl']['ros__parameters'])

    # GH02 uses Gazebo world coordinates. The rear axle is behind the body origin.
    if amcl_config and Path(amcl_config).resolve() == (config_dir / 'gh02_amcl.yaml').resolve():
        import math
        yaw = float(LaunchConfiguration('yaw').perform(context))
        params['amcl']['ros__parameters']['initial_pose'].update(
            x=float(LaunchConfiguration('x').perform(context)) - 0.3395 * math.cos(yaw),
            y=float(LaunchConfiguration('y').perform(context)) - 0.3395 * math.sin(yaw),
            yaw=yaw,
        )

    configured_file = tempfile.NamedTemporaryFile(
        mode='w', prefix='steering_nav2_', suffix='.yaml', delete=False
    )
    yaml.safe_dump(params, configured_file, sort_keys=False)
    configured_file.close()

    costmap = params['global_costmap']['global_costmap']['ros__parameters']
    return [
        Node(
            package='legged_robot_urdf', executable='headland_planner.py',
            parameters=[{
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'footprint': ParameterValue(costmap['footprint'], value_type=str),
                'padding': costmap['footprint_padding'],
                'radius': params['planner_server']['ros__parameters']['GridBased']['minimum_turning_radius'],
            }],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_share, 'launch', 'bringup_launch.py')
            ),
            launch_arguments={
                'map': LaunchConfiguration('map'),
                'params_file': configured_file.name,
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'slam': LaunchConfiguration('slam'),
                'autostart': 'True',
                'use_composition': LaunchConfiguration('nav_composition'),
            }.items(),
        )
    ]


def aisle_view(default_view):
    # Hide only RViz overlays. Nav2 still consumes both costmaps.
    view = yaml.safe_load(Path(default_view).read_text())
    overlays = {'/global_costmap/costmap', '/local_costmap/costmap', '/downsampled_costmap'}
    for group in view['Visualization Manager']['Displays']:
        for display in group.get('Displays', []):
            topic = display.get('Topic', {}).get('Value')
            if topic in overlays:
                display.update({'Enabled': False, 'Value': False})
            if topic == '/plan':
                display.update({'Name': 'Original plan', 'Enabled': False, 'Value': False})
    view['Visualization Manager']['Displays'].append({
        'Class': 'rviz_default_plugins/MarkerArray', 'Name': 'Maneuver (green forward, orange reverse)',
        'Enabled': True, 'Value': True, 'Namespaces': {},
        'Topic': {'Value': '/maneuver_plan', 'Depth': 1, 'History Policy': 'Keep Last',
                  'Reliability Policy': 'Reliable', 'Durability Policy': 'Volatile'},
    })
    with tempfile.NamedTemporaryFile(mode='w', suffix='.rviz', delete=False) as output:
        atexit.register(Path(output.name).unlink, missing_ok=True)
        yaml.safe_dump(view, output, sort_keys=False)
    return output.name


def generate_launch_description():
    bringup_share = get_package_share_directory('legged_robot_urdf')
    description_share = get_package_share_directory('legged_robot_urdf')
    nav2_share = get_package_share_directory('nav2_bringup')
    ros_gz_share = get_package_share_directory('ros_gz_sim')

    workspace_dir = os.path.normpath(
        os.path.join(bringup_share, '..', '..', '..', '..')
    )
    default_world = os.path.join(
        bringup_share, 'worlds', 'gh02.sdf'
    )
    default_map = os.path.join(bringup_share, 'maps', 'gh02_ground_truth.yaml')
    urdf_path = os.path.join(description_share, 'urdf', 'legged_robot.urdf')
    bridge_path = os.path.join(
        bringup_share, 'config', 'navigation_bridge.yaml'
    )
    package_share_parent = os.path.dirname(description_share)
    rviz_path = os.path.join(nav2_share, 'rviz', 'nav2_default_view.rviz')

    use_sim_time = LaunchConfiguration('use_sim_time')
    robot_description = ParameterValue(
        PythonExpression([
            repr(Path(urdf_path).read_text()), ".replace('<update_rate>100</update_rate>', ",
            "'<update_rate>1000</update_rate>' if '", LaunchConfiguration('benchmark_inputs'),
            "'.lower() == 'true' else '<update_rate>100</update_rate>', 1)"
        ]), value_type=str
    )

    return LaunchDescription([
        DeclareLaunchArgument('tracking', default_value='mpc', choices=['mpc', 'pid', 'rpp']),
        DeclareLaunchArgument('fast_lio_diagnostics', default_value='False'),
        DeclareLaunchArgument('ekf_control', default_value='/cmd_vel_safe'),
        DeclareLaunchArgument('estimator', default_value='ekf'),
        DeclareLaunchArgument('amcl_config', default_value=os.path.join(bringup_share, 'config', 'gh02_amcl.yaml')),
        DeclareLaunchArgument('lio_config', default_value=''),
        DeclareLaunchArgument('lio_output', default_value='imu'),
        DeclareLaunchArgument('simulation', default_value='True'),
        DeclareLaunchArgument('gui', default_value='True'),
        DeclareLaunchArgument('benchmark_inputs', default_value='True'),
        DeclareLaunchArgument('nav', default_value='True'),
        DeclareLaunchArgument('nav_composition', default_value='False'),
        DeclareLaunchArgument('gyro_std', default_value='0.005'),
        DeclareLaunchArgument('accel_std', default_value='0.0'),
        DeclareLaunchArgument('seed', default_value='7'),
        DeclareLaunchArgument('world', default_value=default_world),
        DeclareLaunchArgument('map', default_value=default_map),
        DeclareLaunchArgument('use_sim_time', default_value='True'),
        DeclareLaunchArgument('slam', default_value='False'),
        DeclareLaunchArgument('rviz', default_value='True'),
        DeclareLaunchArgument('x', default_value='2.3395'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='0.98'),
        DeclareLaunchArgument('yaw', default_value='0.0'),

        SetEnvironmentVariable(
            'GZ_SIM_RESOURCE_PATH',
            package_share_parent + os.pathsep
            + workspace_dir + os.pathsep
            + os.environ.get('GZ_SIM_RESOURCE_PATH', ''),
        ),
        SetEnvironmentVariable(
            'IGN_GAZEBO_RESOURCE_PATH',
            package_share_parent + os.pathsep
            + workspace_dir + os.pathsep
            + os.environ.get('IGN_GAZEBO_RESOURCE_PATH', ''),
        ),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': use_sim_time,
            }],
            output='screen',
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(ros_gz_share, 'launch', 'gz_sim.launch.py')
            ),
            condition=IfCondition(LaunchConfiguration('simulation')),
            launch_arguments={
                'gz_args': [LaunchConfiguration('world'), PythonExpression(["' -r' if '", LaunchConfiguration('gui'), "'.lower() == 'true' else ' -r -s'"])]
            }.items(),
        ),

        Node(
            package='ros_gz_sim',
            executable='create',
            condition=IfCondition(LaunchConfiguration('simulation')),
            arguments=[
                '-name', 'legged_robot',
                '-topic', 'robot_description',
                '-x', LaunchConfiguration('x'),
                '-y', LaunchConfiguration('y'),
                '-z', LaunchConfiguration('z'),
                '-Y', LaunchConfiguration('yaw'),
            ],
            output='screen',
        ),

        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            condition=IfCondition(LaunchConfiguration('simulation')),
            parameters=[{'config_file': bridge_path}],
            output='screen',
        ),

        Node(package='legged_robot_urdf', executable='benchmark_cloud',
             remappings=[('/livox/points', '/livox/points_filtered')],
             condition=IfCondition(PythonExpression(["'", LaunchConfiguration('benchmark_inputs'), "'.lower() == 'true' and '", LaunchConfiguration('simulation'), "'.lower() == 'true'"])),
             parameters=[{'use_sim_time': use_sim_time}], output='screen'),

        Node(package='legged_robot_urdf', executable='benchmark_imu.py',
             condition=IfCondition(PythonExpression(["'", LaunchConfiguration('benchmark_inputs'), "'.lower() == 'true' and '", LaunchConfiguration('simulation'), "'.lower() == 'true'"])),
             parameters=[{'use_sim_time': use_sim_time, 'gyro_std': LaunchConfiguration('gyro_std'),
                          'accel_std': LaunchConfiguration('accel_std'), 'seed': LaunchConfiguration('seed')}]),

        # AMCL and Nav2 consume one horizontal LaserScan projection. The full
        # PointCloud2 stream stays available independently for RViz.
        Node(
            package='legged_robot_urdf',
            executable='livox_cloud_to_scan',
            name='livox_cloud_to_scan',
            remappings=[('/imu/data', PythonExpression(["'/benchmark/imu' if '", LaunchConfiguration('benchmark_inputs'), "'.lower() == 'true' else '/imu/data'"]))],
            parameters=[{
                'self_filter': True,
                'level_scan': True,
                'min_height': 0.07,
                'max_height': 1.10,
                'angle_increment': 0.005,
                'scan_time': 0.1,
                'range_min': 0.10,
                'range_max': 12.0,
                'use_sim_time': use_sim_time,
            }],
            output='screen',
        ),

        Node(
            package='legged_robot_urdf',
            executable='ackermann_cmd_filter',
            name='ackermann_cmd_filter',
            parameters=[{
                'minimum_turning_speed': 0.05,
                'use_sim_time': use_sim_time,
            }],
            output='screen',
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup_share, 'launch', 'estimator.launch.py')),
            launch_arguments={'estimator': LaunchConfiguration('estimator'),
                              'fast_lio_diagnostics': LaunchConfiguration('fast_lio_diagnostics'),
                              'ekf_control': LaunchConfiguration('ekf_control'),
                              'lio_config': LaunchConfiguration('lio_config'),
                              'lio_output': LaunchConfiguration('lio_output'),
                              'use_sim_time': use_sim_time,
                              'benchmark_inputs': LaunchConfiguration('benchmark_inputs')}.items(),
        ),

        OpaqueFunction(function=launch_nav2),

        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', aisle_view(rviz_path)],
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(LaunchConfiguration('rviz')),
            output='screen',
        ),
    ])
