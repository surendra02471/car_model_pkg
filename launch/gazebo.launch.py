import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess, TimerAction
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition

def generate_launch_description():
    
    # Package name
    pkg_name = 'car_model_pkg'
    
    # Paths
    pkg_share = get_package_share_directory(pkg_name)
    urdf_file = os.path.join(pkg_share, 'urdf', 'car.xacro')
    world_file = os.path.join(pkg_share, 'worlds', 'my_world.xacro')
    slam_params_file = os.path.join(pkg_share, 'config', 'slam_toolbox.yaml')
    ekf_params_file = os.path.join(pkg_share, 'config', 'ekf.yaml')  
    
    # Launch Arguments
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    world_arg = DeclareLaunchArgument(
        'world',
        default_value=world_file,
        description='Full path to world file to load'
    )
    
    # Process URDF with xacro - FIXED: Wrapped in ParameterValue
    robot_description_content = ParameterValue(
        Command(['xacro ', urdf_file]),
        value_type=str
    )
    robot_description = {'robot_description': robot_description_content}
    
    # Robot State Publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description, {'use_sim_time': use_sim_time}]
    )
    
    # Gazebo Fortress (Ignition Gazebo)
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(
                get_package_share_directory('ros_gz_sim'),
                'launch',
                'gz_sim.launch.py'
            )
        ]),
        launch_arguments={
            'gz_args': ['-r ', LaunchConfiguration('world')]
        }.items()
    )
    
    # Spawn Robot in Gazebo (delayed to ensure Gazebo is ready)
    spawn_robot = TimerAction(
        period=3.0,
        actions=[
            Node(
                package='ros_gz_sim',
                executable='create',
                arguments=[
                    '-name', 'my_car',
                    '-topic', 'robot_description',
                    '-x', '0.0',
                    '-y', '0.0',
                    '-z', '0.5'
                ],
                output='screen'
            )
        ]
    )
    
    # Bridge for Odometry: Gazebo -> ROS 2
    bridge_odom = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/model/my_car/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry'
        ],
        remappings=[
            ('/model/my_car/odometry', '/odom')
        ],
        output='screen'
    )
    
    # EKF Node - Publishes odom->base_link transform
    robot_localization_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[
            ekf_params_file,
            {'use_sim_time': use_sim_time}
        ]
    )
    
    # Bridge for LiDAR: Gazebo -> ROS 2
    bridge_lidar = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/model/my_car/sensor/lidar/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'
        ],
        remappings=[
            ('/model/my_car/sensor/lidar/scan', '/scan')
        ],
        output='screen'
    )
    
    # Bridge for Clock: Gazebo -> ROS 2
    bridge_clock = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
        ],
        output='screen'
    )
    
    # SLAM Toolbox Node
    slam_toolbox = TimerAction(
        period=5.0,
        actions=[
            Node(
                package='slam_toolbox',
                executable='async_slam_toolbox_node',
                name='slam_toolbox',
                output='screen',
                parameters=[
                    slam_params_file,
                    {'use_sim_time': use_sim_time}
                ]
            )
        ]
    )
    
    # Delay controller spawning to ensure Gazebo and robot are fully loaded
    spawn_joint_state_broadcaster = TimerAction(
        period=6.0,
        actions=[
            ExecuteProcess(
                cmd=['ros2', 'control', 'load_controller', '--set-state', 'active',
                     'joint_state_broadcaster'],
                output='screen'
            )
        ]
    )
    
    spawn_wheel_velocity_controller = TimerAction(
        period=8.0,
        actions=[
            ExecuteProcess(
                cmd=['ros2', 'control', 'load_controller', '--set-state', 'active',
                     'wheel_velocity_controller'],
                output='screen'
            )
        ]
    )
    
    spawn_steering_position_controller = TimerAction(
        period=10.0,
        actions=[
            ExecuteProcess(
                cmd=['ros2', 'control', 'load_controller', '--set-state', 'active',
                     'steering_position_controller'],
                output='screen'
            )
        ]
    )
    
    # RViz2 - Delayed start to ensure Gazebo and all controllers are fully loaded
    rviz_config_file = os.path.join(pkg_share, 'config', 'car.rviz')
    rviz = TimerAction(
        period=12.0,
        actions=[
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                arguments=['-d', rviz_config_file],
                parameters=[{'use_sim_time': use_sim_time}],
                output='screen',
                condition=IfCondition(LaunchConfiguration('rviz', default='true'))
            )
        ]
    )
    
    return LaunchDescription([
        world_arg,
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        robot_state_publisher,
        gazebo,
        spawn_robot,
        bridge_odom,
        robot_localization_node,  # ADDED: EKF node for odom->base_link transform
        bridge_lidar,
        bridge_clock,
        slam_toolbox,
        spawn_joint_state_broadcaster,
        spawn_wheel_velocity_controller,
        spawn_steering_position_controller,
        rviz
    ])