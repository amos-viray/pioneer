# pioneer_sim.launch.py

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess

def generate_launch_description():
    return LaunchDescription([

        # --- Gazebo
        ExecuteProcess(
            cmd=['gz', 'sim', 'basic_urdf.sdf'],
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
            arguments=['/camera/camera/image@sensor_msgs/msg/Image[gz.msgs.Image'],
            output='screen'
        ),

        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=['/camera/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo'],
            output='screen'
        ),

        # --- IMU bridge
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=['/imu@sensor_msgs/msg/Imu[gz.msgs.Imu'],
            output='screen'
        ),

        # --- Static TF for lidar
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['0', '0', '0.1', '0', '0', '0', 'base_link', 'laser_frame']
        ),

        # --- Robot State Publisher
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{
                'robot_description': open('/home/ws/robots/pioneer.urdf').read()
            }]
        ),

        # --- Joint State Publisher GUI
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui'
        ),

        # --- RViz
        Node(
            package='rviz2',
            executable='rviz2'
        )
    ])