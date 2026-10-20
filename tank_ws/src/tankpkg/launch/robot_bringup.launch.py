import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

    # 3. Your custom tank motor subscriber node
    motor_sub_node = Node(
        package='tankpkg',
        executable='motor_sub',
        name='tank_motor_controller',
        output='screen'
    )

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
        camera_launch,
        motor_sub_node
    ])