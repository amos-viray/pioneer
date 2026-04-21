from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess

def generate_launch_description():
    return LaunchDescription([

        # --- Gazebo
        ExecuteProcess(
            cmd=['gz', 'sim', '-r', '/home/ws/worlds/basic_urdf.sdf'],
            output='screen'
        ),

        # --- Lidar bridge
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=['/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'],
            output='screen'
        ),

        # --- Camera bridge
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=['/camera/image@sensor_msgs/msg/Image[gz.msgs.Image'],
            output='screen'
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=['/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo'],
            output='screen'
        ),

        # --- IMU bridge
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=['/imu@sensor_msgs/msg/Imu@gz.msgs.IMU'],
            output='screen'
        ),

        # --- Joint states bridge (FIX 3: was missing entirely)
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=['/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model'],
            output='screen'
        ),

        # --- Static TF for lidar
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['0', '0', '0.1', '0', '0', '0', 'chassis', 'laser_frame'],
            parameters=[{'use_sim_time': True}]
        ),

        # --- Temporary static map->odom until SLAM takes over (FIX 2)
        # Remove this once SLAM is confirmed working
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom'],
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

        # --- Odometry bridge
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=['/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry'],
            output='screen'
        ),

        # --- TF bridge
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=['/model/pioneer/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'],
            remappings=[('/model/pioneer/tf', '/tf')],
            output='screen'
        ),

        # --- cmd_vel bridge
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=['/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist'],
            output='screen'
        ),

        # --- SLAM Toolbox
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=['/home/ws/ws/src/pioneer_nav/config/slam_params.yaml']
        ),

        Node(
            package='nav2_map_server',
            executable='map_server',
            parameters=[{
                'yaml_filename': '/home/ws/maps/pion_map/map.yaml',
                'use_sim_time': True
            }]
        ),

        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=['/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model'],
            output='screen'
        ),

        # FIX 1: joint_state_publisher_gui removed — Gazebo is the source of truth

        # --- RViz
        Node(
            package='rviz2',
            executable='rviz2',
        )
    ])