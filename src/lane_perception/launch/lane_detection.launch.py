from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    
    video_publisher_node = Node(
        package='lane_perception',
        executable='video_publisher',
        name='video_publisher_node',
        output='screen'
    )

    lane_perception_node = Node(
        package='lane_perception',
        executable='lane_perception',
        name='lane_perception_node',
        output='screen'
    )

    return LaunchDescription([
        video_publisher_node,           # Starts the video publisher.
        lane_perception_node,           # Starts the lane perception node.
    ])
