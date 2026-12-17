import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    launch_description = []
    environment_name = os.environ.get('ENV_NAME', 'empty')
    if environment_name == 'empty':
        # empty world, no octomap needed
        pass
    else:
        world_name = environment_name
        bt_file = os.path.join(
        get_package_share_directory('cf_autonomy'),
        'worlds', world_name,'meshes', world_name+'.binvox.bt')

        launch_description.append(
            Node(
               package='octomap_server',
               executable='octomap_server_node',
               name='octomap_server_node',
               parameters=[{'octomap_path': bt_file, 'frame_id': 'world'}],
               output='screen'
           ))
    
    return LaunchDescription(launch_description)