"""Noe Sanchez's Basalt controller on our drones: leader, panel, and per drone one Basalt
control_node and one basalt_adapter (see basalt_adapter.py). Like formation.launch.py, MAVROS,
odom_relay and command_bridge run separately; the bridge takes both parameter files too:

    ros2 run swarm_nodes command_bridge --ros-args --params-file .../formation.yaml \
        --params-file .../basalt.yaml
    ros2 launch swarm_formation basalt.launch.py use_sim_time:=true    # SITL + Gazebo

control_node comes from Noe's basalt_sim package, built in its own workspace and sourced before
this launch. Its topics are all absolute (/control_1/..., /model/x500_1/...), so each copy is
remapped into its drone's namespace.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

NAMESPACES = ['drone1', 'drone2', 'drone3', 'drone4']
# control_node's own topics, other than its odometry input; kept under /droneN/basalt/.
BASALT_TOPICS = ['control_force', 'error', 'sigma', 'K_values', 'feedforward', 'gains', 'gains2',
                 'gains3', 'kill_switch', 'feed_toggle']


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare('swarm_formation'), 'config'])
    params = [LaunchConfiguration('params_file'), LaunchConfiguration('basalt_params_file'),
              {'use_sim_time': LaunchConfiguration('use_sim_time')}]

    per_drone = []
    for ns in NAMESPACES:
        per_drone.append(Node(
            package=LaunchConfiguration('basalt_package'), executable='control_node',
            name='basalt_control', namespace=ns, output='log',
            parameters=[{'tf_namespace': f'{ns}_basalt'}],
            # basalt/odom and basalt/reference: our odom and formation_target, made reliable.
            remappings=[('/model/x500_1/odometry', f'/{ns}/basalt/odom'),
                        ('/control_1/reference/pose', f'/{ns}/basalt/reference'),
                        ('/x500_1/command/motor_speed', f'/{ns}/basalt/motor_speed')]
            + [(f'/control_1/{t}', f'/{ns}/basalt/{t}') for t in BASALT_TOPICS]))
        # Named formation_controller so the panel's CTRL buttons and indicators reach it.
        per_drone.append(Node(
            package='swarm_formation', executable='basalt_adapter',
            name='formation_controller', namespace=ns, output='screen', parameters=params))

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('panel', default_value='true'),
        DeclareLaunchArgument('params_file', default_value=PathJoinSubstitution(
            [config, 'formation.yaml'])),
        DeclareLaunchArgument('basalt_params_file', default_value=PathJoinSubstitution(
            [config, 'basalt.yaml'])),
        DeclareLaunchArgument('basalt_package', default_value='basalt_sim'),

        Node(package='swarm_formation', executable='gz_clock', name='gz_clock',
             condition=IfCondition(LaunchConfiguration('use_sim_time'))),
        Node(package='swarm_formation', executable='formation_leader',
             name='formation_leader', output='screen', parameters=params),
        *per_drone,
        Node(package='swarm_formation', executable='formation_panel', name='formation_panel',
             parameters=params, condition=IfCondition(LaunchConfiguration('panel'))),
    ])
