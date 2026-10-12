import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # Path to your ydlidar.yaml parameters file
    ydlidar_params_file = os.path.expanduser(
        '~/ITRobotics-Project_SWARM/ydlidar_ws/src/ydlidar_ros2_driver/params/ydlidar.yaml'
    )

    # 1. YDLIDAR Driver Node with parameters
    ydlidar_node = Node(
        package='ydlidar_ros2_driver',
        executable='ydlidar_ros2_driver_node',
        name='ydlidar_ros2_driver_node',
        output='screen',
        parameters=[ydlidar_params_file]
    )

    # 2. Static Transform Publisher (base_link to laser_frame)
    static_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_pub_laser',
        arguments=['0', '0', '0.02', '0', '0', '0', 'base_link', 'laser_frame'],
        output='screen'
    )

    # 3. Your custom tank motor subscriber node
    motor_sub_node = Node(
        package='tankpkg',
        executable='motor_sub',
        name='tank_motor_controller',
        output='screen'
    )

    return LaunchDescription([
        ydlidar_node,
        static_tf_node,
        motor_sub_node
    ])