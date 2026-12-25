import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    share = get_package_share_directory('ahmed_sim')
    task = LaunchConfiguration('world').perform(context)      # task1 or task2
    world = os.path.join(share, 'worlds', task + '.sdf')
    robot = os.path.join(share, 'models', 'ahmed.sdf')
    start_y = float(LaunchConfiguration('start_y').perform(context))
    start_yaw = LaunchConfiguration('start_yaw').perform(context)
    y = str((-0.2 if task.startswith('task2') else 0.0) + start_y)   # task 2 starts in the right lane
    gz_launch = os.path.join(get_package_share_directory('ros_gz_sim'),
                             'launch', 'gz_sim.launch.py')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch),
        launch_arguments={'gz_args': f'-r {world} --render-engine ogre'}.items())

    spawn = Node(package='ros_gz_sim', executable='create',
                 arguments=['-file', robot, '-name', 'ahmed',
                            '-x', '0.0', '-y', y, '-z', '0.005', '-Y', start_yaw])

    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge',
                  parameters=[{'config_file': os.path.join(share, 'config', 'bridge.yaml'),
                               'use_sim_time': True}])
    lane = Node(package='ahmed_sim', executable='lane_detector', output='screen',
                parameters=[{'use_sim_time': True}])
    loc = Node(package='ahmed_sim', executable='localization', output='screen',
               parameters=[{'use_sim_time': True}])
    obst = Node(package='ahmed_sim', executable='obstacle_detector', output='screen',
                parameters=[{'use_sim_time': True}])
    evalr = Node(package='ahmed_sim', executable='evaluator', output='screen',
                 parameters=[{'use_sim_time': True, 'task': task}])
    nodes = [gazebo, spawn, bridge, lane, loc, obst, evalr]
    if LaunchConfiguration('drive').perform(context) == 'true':
        nodes.append(Node(package='ahmed_sim', executable='mission_control', output='screen',
                          parameters=[{'use_sim_time': True, 'task': task,
                                       'v_ref': float(LaunchConfiguration('speed').perform(context))}]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='task1',
                              description='task1 or task2'),
        DeclareLaunchArgument('drive', default_value='true',
                              description='start the controller (true/false)'),
        DeclareLaunchArgument('speed', default_value='0.4',
                              description='cruise speed in m/s'),
        DeclareLaunchArgument('start_y', default_value='0.0',
                              description='start offset from the lane centre (m, left +)'),
        DeclareLaunchArgument('start_yaw', default_value='0.0',
                              description='start rotation (rad, left +)'),
        OpaqueFunction(function=launch_setup),
    ])
