import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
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
    ekf_params_file = os.path.join(pkg_share, 'config', 'ekf.yaml')
    nav2_params_file = os.path.join(pkg_share, 'config', 'nav2_params.yaml')
    bt_xml_file = os.path.join(pkg_share, 'config', 'behavior_trees', 'navigate_w_replanning_and_recovery.xml')
    map_file = '/home/surendra/ros2_ws/src/car_model_pkg/maps/my_map.yaml'
    rviz_config_file = os.path.join(pkg_share, 'config', 'car.rviz')
    
    # Launch Arguments
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    map_yaml_file = LaunchConfiguration('map')
    
    # Declare arguments
    world_arg = DeclareLaunchArgument(
        'world',
        default_value=world_file,
        description='Full path to world file to load'
    )
    
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation time'
    )
    
    map_arg = DeclareLaunchArgument(
        'map',
        default_value=map_file,
        description='Full path to map yaml file for AMCL'
    )
    
    autostart_arg = DeclareLaunchArgument(
        'autostart',
        default_value='true',
        description='Automatically start Nav2 nodes'
    )
    
    rviz_arg = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='Launch RViz2'
    )
    
    # Process URDF with xacro
    robot_description_content = ParameterValue(
        Command(['xacro ', urdf_file]),
        value_type=str
    )
    robot_description = {'robot_description': robot_description_content}
    
    # ========== CORE SIMULATION NODES ==========
    
    # Robot State Publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description, {'use_sim_time': use_sim_time}]
    )
    
    # Gazebo Fortress
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(
                get_package_share_directory('ros_gz_sim'),
                'launch',
                'gz_sim.launch.py'
            )
        ]),
        launch_arguments={
            'gz_args': ['-r -v 4 ', LaunchConfiguration('world')]  # Removed paused, starts running
        }.items()
    )
    
    # Spawn Robot in Gazebo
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
    
    # ========== BRIDGES ==========
    
    bridge_odom = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/model/my_car/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry'],
        remappings=[('/model/my_car/odometry', '/odom')],
        output='screen'
    )
    
    bridge_lidar = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/model/my_car/sensor/lidar/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'],
        remappings=[('/model/my_car/sensor/lidar/scan', '/scan')],
        output='screen'
    )
    
    bridge_clock = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen'
    )
    
    # ========== LOCALIZATION ==========
    
    # EKF Node
    robot_localization_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_params_file, {'use_sim_time': use_sim_time}]
    )
    
    # Static transform: map -> odom (temporary initial transform)
    # This will be replaced by AMCL once it's running
    static_map_odom_transform = TimerAction(
        period=6.0,  # Increased from 4.0 to wait for clock to stabilize
        actions=[
            Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name='static_map_odom_publisher',
                arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom'],
                parameters=[{'use_sim_time': use_sim_time}],
                output='screen'
            )
        ]
    )
    
    # Map Server (loads saved map)
    map_server_node = TimerAction(
        period=10.0,  # Increased from 8.0 to wait for clock
        actions=[
            Node(
                package='nav2_map_server',
                executable='map_server',
                name='map_server',
                output='screen',
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'yaml_filename': map_yaml_file
                }]
            )
        ]
    )
    
    # AMCL (localization on saved map)
    amcl_node = TimerAction(
        period=12.0,  # Increased from 10.0
        actions=[
            Node(
                package='nav2_amcl',
                executable='amcl',
                name='amcl',
                output='screen',
                parameters=[nav2_params_file]
            )
        ]
    )
    
    # Lifecycle Manager for AMCL and Map Server
    lifecycle_manager_localization = TimerAction(
        period=14.0,  # Increased from 12.0
        actions=[
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_localization',
                output='screen',
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'autostart': autostart,
                    'node_names': ['map_server', 'amcl']
                }]
            )
        ]
    )
    
    # ========== CONTROLLERS ==========
    
    spawn_joint_state_broadcaster = TimerAction(
        period=10.0,
        actions=[
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=['joint_state_broadcaster'],
                output='screen'
            )
        ]
    )
    
    spawn_wheel_velocity_controller = TimerAction(
        period=12.0,
        actions=[
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=['wheel_velocity_controller'],
                output='screen'
            )
        ]
    )
    
    spawn_steering_position_controller = TimerAction(
        period=14.0,
        actions=[
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=['steering_position_controller'],
                output='screen'
            )
        ]
    )
    
    # ========== NAVIGATION ==========
    
    # Car Controller (Twist to Ackermann)
    controller_node = TimerAction(
        period=16.0,
        actions=[
            Node(
                package='car_model_pkg',
                executable='controller_node',
                name='controller',
                output='screen',
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'max_steering_angle': 0.5,
                    'max_velocity': 1.0,
                    'wheel_radius': 0.1,
                    'wheelbase': 1.0,
                    'track_width': 0.55
                }]
            )
        ]
    )
    
    # Nav2 Controller Server
    controller_server = TimerAction(
        period=20.0,  # Increased from 18.0
        actions=[
            Node(
                package='nav2_controller',
                executable='controller_server',
                name='controller_server',
                output='screen',
                parameters=[nav2_params_file, {'use_sim_time': use_sim_time}]
            )
        ]
    )
    
    # Nav2 Planner Server
    planner_server = TimerAction(
        period=20.0,  # Increased from 18.0
        actions=[
            Node(
                package='nav2_planner',
                executable='planner_server',
                name='planner_server',
                output='screen',
                parameters=[nav2_params_file, {'use_sim_time': use_sim_time}]
            )
        ]
    )
    
    # Nav2 Behavior Server
    behavior_server = TimerAction(
        period=20.0,  # Increased from 18.0
        actions=[
            Node(
                package='nav2_behaviors',
                executable='behavior_server',
                name='behavior_server',
                output='screen',
                parameters=[nav2_params_file, {'use_sim_time': use_sim_time}]
            )
        ]
    )
    
    # Nav2 BT Navigator
    bt_navigator = TimerAction(
        period=20.0,  # Increased from 18.0
        actions=[
            Node(
                package='nav2_bt_navigator',
                executable='bt_navigator',
                name='bt_navigator',
                output='screen',
                parameters=[
                    nav2_params_file,
                    {'use_sim_time': use_sim_time},
                    {'default_nav_to_pose_bt_xml': bt_xml_file}
                ]
            )
        ]
    )
    
    # Nav2 Waypoint Follower
    waypoint_follower = TimerAction(
        period=20.0,  # Increased from 18.0
        actions=[
            Node(
                package='nav2_waypoint_follower',
                executable='waypoint_follower',
                name='waypoint_follower',
                output='screen',
                parameters=[nav2_params_file, {'use_sim_time': use_sim_time}]
            )
        ]
    )
    
    # Nav2 Velocity Smoother
    velocity_smoother = TimerAction(
        period=20.0,  # Increased from 18.0
        actions=[
            Node(
                package='nav2_velocity_smoother',
                executable='velocity_smoother',
                name='velocity_smoother',
                output='screen',
                parameters=[nav2_params_file, {'use_sim_time': use_sim_time}]
            )
        ]
    )
    
    # Lifecycle Manager for Navigation
    lifecycle_manager_navigation = TimerAction(
        period=26.0,  # Increased from 24.0 to give even more time
        actions=[
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_navigation',
                output='screen',
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'autostart': autostart,
                    'node_names': [
                        'controller_server',
                        'planner_server',
                        'behavior_server',
                        'bt_navigator',
                        'waypoint_follower',
                        'velocity_smoother'
                    ]
                }]
            )
        ]
    )
    
    # ========== VISUALIZATION ==========
    
    rviz = TimerAction(
        period=25.0,  # Increased from 22.0
        actions=[
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                arguments=['-d', rviz_config_file],
                parameters=[{'use_sim_time': use_sim_time}],
                output='screen',
                condition=IfCondition(LaunchConfiguration('rviz'))
            )
        ]
    )
    
    return LaunchDescription([
        # ========== ARGUMENTS ==========
        world_arg,
        use_sim_time_arg,
        map_arg,
        autostart_arg,
        rviz_arg,
        
        # ========== CORE ==========
        robot_state_publisher,
        gazebo,
        spawn_robot,
        
        # ========== BRIDGES ==========
        bridge_odom,
        bridge_lidar,
        bridge_clock,
        
        # ========== LOCALIZATION (AMCL) ==========
        robot_localization_node,
        static_map_odom_transform,  # NEW: Temporary map->odom transform
        map_server_node,
        amcl_node,
        lifecycle_manager_localization,
        
        # ========== CONTROLLERS ==========
        spawn_joint_state_broadcaster,
        spawn_wheel_velocity_controller,
        spawn_steering_position_controller,
        
        # ========== NAVIGATION (Nav2) ==========
        controller_node,
        controller_server,
        planner_server,
        behavior_server,
        bt_navigator,
        waypoint_follower,
        velocity_smoother,
        lifecycle_manager_navigation,
        
        # ========== VISUALIZATION ==========
        rviz
    ])