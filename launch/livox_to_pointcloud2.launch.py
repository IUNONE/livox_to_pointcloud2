from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'input_topic',
            default_value='/livox/lidar',
            description='Input topic for Livox custom messages'
        ),
        
        DeclareLaunchArgument(
            'output_topic',
            default_value='/livox/lidar_pointcloud2',
            description='Output topic for PointCloud2 messages'
        ),
        
        DeclareLaunchArgument(
            'queue_size',
            default_value='10',
            description='Queue size for publishers and subscribers'
        ),
        
        Node(
            package='livox_to_pointcloud2',
            executable='livox_to_pointcloud2_node',
            name='livox_to_pointcloud2_node',
            parameters=[{
                'input_topic': LaunchConfiguration('input_topic'),
                'output_topic': LaunchConfiguration('output_topic'),
                'queue_size': LaunchConfiguration('queue_size')
            }],
            output='screen'
        )
    ])
