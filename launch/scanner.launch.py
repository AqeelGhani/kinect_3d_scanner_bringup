import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    bringup_dir = get_package_share_directory('kinect_3d_scanner_bringup')
    kinect_config = os.path.join(bringup_dir, 'config', 'kinect.yaml')

    container = ComposableNodeContainer(
        name='kinect_scanner_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
            ComposableNode(
                package='kinectv1_ros2',
                plugin='kinectv1_ros2::KinectV1ROS2Pub',
                name='kinect_v1_node',
                parameters=[kinect_config],
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
        ],
        output='screen',
    )

    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='kinect_base_to_rgb_tf',
        arguments=[
            '--x', '0', '--y', '0', '--z', '0',
            '--roll', '-1.5708', '--pitch', '0', '--yaw', '-1.5708',
            '--frame-id', 'kinect_link',
            '--child-frame-id', 'kinect_rgb_optical_frame',
        ],
    )

    return LaunchDescription([
        container,
        static_tf,
    ])