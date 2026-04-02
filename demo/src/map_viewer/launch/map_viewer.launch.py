from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile


def generate_launch_description():
    share_dir = get_package_share_directory('map_viewer')
    default_params = f'{share_dir}/config/map_viewer_params.yaml'

    params_file = LaunchConfiguration('params_file')
    world_file_path = LaunchConfiguration('world_file_path')
    output_dir = LaunchConfiguration('output_dir')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file', default_value=default_params),
        DeclareLaunchArgument(
            'world_file_path',
            description='Absolute path to the .world SDF file.'),
        DeclareLaunchArgument(
            'output_dir', default_value='/workspace/output'),
        Node(
            package='map_viewer',
            executable='map_viewer_node',
            name='map_viewer_node',
            output='screen',
            parameters=[
                ParameterFile(params_file, allow_substs=True),
                {
                    'world_file_path': world_file_path,
                    'output_dir': output_dir,
                },
            ],
        ),
    ])
