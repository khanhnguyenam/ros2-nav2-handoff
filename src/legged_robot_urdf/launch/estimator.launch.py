"""One estimator owns odom -> base_link. Algorithms are upstream executables."""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def setup(context):
    method=LaunchConfiguration('estimator').perform(context)
    lio_config=LaunchConfiguration('lio_config').perform(context)
    lio_output=LaunchConfiguration('lio_output').perform(context)
    sim=LaunchConfiguration('use_sim_time')
    bench=LaunchConfiguration('benchmark_inputs').perform(context).lower()=='true'
    share=get_package_share_directory('legged_robot_urdf')
    config=lambda name:os.path.join(share,'config',name)
    if method=='ekf':
        return [Node(package='legged_robot_urdf',executable='imu_covariance.py',remappings=[('/imu/data','/benchmark/imu')] if bench else [],parameters=[{'use_sim_time':sim}]),
                Node(package='robot_localization',executable='ekf_node',name='ekf_filter_node',parameters=[config('ekf.yaml'),{'use_sim_time':sim}],output='screen')]
    native=[('/tf','/benchmark/upstream_tf')]
    if method=='kiss_icp':
        nodes=[Node(package='kiss_icp',executable='kiss_icp_node',name='kiss_icp_node',
             parameters=[config('kiss_icp.yaml'),{'use_sim_time':sim}],remappings=native+[
                 ('pointcloud_topic','/benchmark/points'),('kiss/odometry','/benchmark/upstream_odom')],output='screen')]
        offset=[0.,0.,0.]
    elif method=='fast_lio2':
        overrides = {'use_sim_time':sim}
        nodes=[Node(package='fast_lio',executable='fastlio_mapping',name='fastlio_mapping',
             parameters=[config('fast_lio2.yaml'),overrides],remappings=native+[('/Odometry','/benchmark/upstream_odom')],output='screen')]
        offset=[0.,0.,.05]
    elif method=='lio_sam':
        if lio_output not in ('imu','mapping','predicted'):raise ValueError('lio_output must be imu, mapping or predicted')
        lio_remap=('odometry/imu' if lio_output=='imu' else 'lio_sam/mapping/odometry','/benchmark/upstream_odom')
        nodes=[Node(package='lio_sam',executable='lio_sam_'+name,name='lio_sam_'+name,
             parameters=[lio_config or config('lio_sam.yaml'),{'use_sim_time':sim}],remappings=native+[lio_remap],output='screen')
               for name in ('imageProjection','featureExtraction','imuPreintegration','mapOptimization')]
        offset=[.72,0.,.05]
    else:raise ValueError('estimator must be ekf, kiss_icp, fast_lio2 or lio_sam')
    nodes.append(Node(package='legged_robot_urdf',executable='estimator_adapter.py',
       parameters=[{'body_offset':offset,'predict_mapping':method=='lio_sam' and lio_output=='predicted','stamp_at_scan_end':method=='kiss_icp','use_sim_time':sim}],output='screen'))
    return nodes


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('estimator',default_value='ekf'),
        DeclareLaunchArgument('use_sim_time',default_value='True'),DeclareLaunchArgument('benchmark_inputs',default_value='False'),
        DeclareLaunchArgument('lio_config',default_value=''),DeclareLaunchArgument('lio_output',default_value='imu'),
        OpaqueFunction(function=setup)])
