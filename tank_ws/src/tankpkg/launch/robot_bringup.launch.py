import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    ros_domain_id = LaunchConfiguration('ros_domain_id')
    aruco_image_topic = LaunchConfiguration('aruco_image_topic')
    aruco_info_topic = LaunchConfiguration('aruco_info_topic')
    aruco_marker_size = LaunchConfiguration('aruco_marker_size')

    motor_sub_node = Node(
        package='tankpkg',
        executable='motor_sub',
        name='tank_motor_controller',
        output='screen'
    )
    aruco_node = Node(
        package='tankpkg',
        executable='aruco_detect',
        name='aruco_detect',
        arguments=['--no-window'],
        parameters=[{'marker_size': aruco_marker_size}],
        output='screen'
    )
    print("Launching OpenNI2 camera node with depth registration disabled.")
    camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('openni2_camera'),
                'launch',
                'camera_only.launch.py'
            )
        ),
        launch_arguments={
            'depth_registration': 'false'
        }.items()
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'ros_domain_id',
            default_value=EnvironmentVariable('ROS_DOMAIN_ID', default_value='0'),
            description='ROS 2 domain shared by all nodes launched here',
        ),
        DeclareLaunchArgument(
            'aruco_image_topic',
            default_value='/camera/rgb/image_raw',
            description='RGB image topic consumed by the ArUco detector',
        ),
        DeclareLaunchArgument(
            'aruco_info_topic',
            default_value='/camera/rgb/camera_info',
            description='Camera calibration topic consumed by the ArUco detector',
        ),
        DeclareLaunchArgument(
            'aruco_marker_size',
            default_value='0.05',
            description='ArUco marker black-square size in metres',
        ),
        SetEnvironmentVariable(name='ROS_DOMAIN_ID', value=ros_domain_id),
        camera_launch,
        motor_sub_node,
        aruco_node,
    ])
