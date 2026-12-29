"""command_bridge on the experiment's parameter files, so it listens to the interface the
controllers publish and takes their limits. Run it in its own terminal (T4), as always: it must
keep streaming holds if the experiment's launch stops.

    ros2 launch swarm_formation bridge.launch.py               # formation.yaml
    ros2 launch swarm_formation bridge.launch.py basalt:=true  # + basalt.yaml (Noe's controller)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare('swarm_formation'), 'config'])
    params = LaunchConfiguration('params_file')
    basalt = LaunchConfiguration('basalt')

    def bridge(parameters, condition):
        return Node(package='swarm_nodes', executable='command_bridge', name='command_bridge',
                    output='screen', parameters=parameters, condition=condition)

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=PathJoinSubstitution(
            [config, 'formation.yaml'])),
        DeclareLaunchArgument('basalt', default_value='false'),
        bridge([params], UnlessCondition(basalt)),
        bridge([params, PathJoinSubstitution([config, 'basalt.yaml'])], IfCondition(basalt)),
    ])
