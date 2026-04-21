import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

    package_name = 'pioneer_nav'
    pkg_share = get_package_share_directory(package_name)

    # Path to your custom Nav2 parameters
    nav2_params = os.path.join(pkg_share, 'config', 'nav2_params.yaml')

    # Path to joystick launch
    joystick_launch_path = os.path.join(pkg_share, 'launch', 'joystick.launch.py')

    joystick_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(joystick_launch_path),
        launch_arguments={'use_sim_time': 'true'}.items()
    )

    # --- CUSTOM PYTHON NODES ---
    # These are defined here so they can be included in the return list
    '''
    cone_detector_node = Node(
        package=package_name,
        executable='cone_detector',
        name='cone_detector',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )
    '''
    waypoint_nav_node = Node(
        package=package_name,
        executable='waypoint_nav',
        name='waypoint_nav',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    return LaunchDescription([
        # --- Gazebo
        ExecuteProcess(
            cmd=['gz', 'sim', '-r', '/home/ws/worlds/basic_urdf.sdf'],
            output='screen'
        ),

        # --- Bridges
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=[
                '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                '/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
                '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
                '/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
                '/camera/depth_image/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
                '/imu@sensor_msgs/msg/Imu@gz.msgs.IMU',
                '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
                '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                '/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
            ],
            parameters=[{'use_sim_time': True}],
            output='screen'
        ),

        # --- Static TF for lidar
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['0', '0', '0.1', '0', '0', '0', 'chassis', 'laser_frame'],
            parameters=[{'use_sim_time': True}]
        ),

        # --- Robot State Publisher
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{
                'robot_description': open('/home/ws/robots/pioneer.urdf').read(),
                'use_sim_time': True
            }]
        ),

        # --- EKF node
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[
                '/home/ws/ws/src/pioneer_nav/config/ekf.yaml',
                {'use_sim_time': True}
            ],
        ),

        # --- Map Server & AMCL
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             parameters=[{'yaml_filename': '/home/ws/maps/new_map1.yaml', 'use_sim_time': True}]),
        Node(package='nav2_amcl', executable='amcl', name='amcl',
             parameters=[{'use_sim_time': True, 'base_frame_id': 'base_link', 'odom_frame_id': 'odom'}]),

        # --- Localization Lifecycle
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_localization',
            parameters=[{'autostart': True, 'node_names': ['map_server', 'amcl'], 'use_sim_time': True}]
        ),

        # --- Nav2 Servers & Custom Logic (Delayed to let Gazebo load)
        TimerAction(
            period=15.0,
            actions=[
                Node(package='nav2_controller', executable='controller_server', name='controller_server', parameters=[nav2_params]),
                Node(package='nav2_planner', executable='planner_server', name='planner_server', parameters=[nav2_params]),
                Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server', parameters=[nav2_params]),
                Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator', parameters=[nav2_params]),
                Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_navigation',
                    parameters=[{'autostart': True, 'use_sim_time': True,
                                 'node_names': ['controller_server', 'planner_server', 'behavior_server', 'bt_navigator']}]),
                
                # Launching your custom logic nodes here
                #cone_detector_node,
                waypoint_nav_node
            ]
        ),

        # --- RViz
        Node(
            package='rviz2',
            executable='rviz2',
            parameters=[{'use_sim_time': True}],
        ),

        joystick_launch
    ])