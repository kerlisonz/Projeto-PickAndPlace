"""Launch único para subir toda a demonstração de Pick-and-Place em ROS 2 + RViz2.

Sobe 6 nós:
  1. robot_state_publisher  -> lê o URDF e publica /tf e /robot_description
  2. ik_solver_node         -> resolve Cinemática Inversa (DLS) sob demanda / por tópico
  3. pick_place_node        -> executa a máquina de estados e publica /joint_states
  4. scene_node             -> publica Mesa 1, Mesa 2, cilindro, rótulos e trilha no RViz2
  5. joint_state_monitor    -> imprime estado das juntas e TCP no terminal
  6. rviz2                  -> visualizador 3D pré-configurado (opcional com use_rviz:=false)

Uso:
  ros2 launch pick_place_demo pick_place.launch.py
  ros2 launch pick_place_demo pick_place.launch.py auto_loop:=false
  ros2 launch pick_place_demo pick_place.launch.py use_rviz:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('pick_place_demo')
    urdf_path = os.path.join(pkg_share, 'urdf', 'pick_place_arm.urdf')
    rviz_config = os.path.join(pkg_share, 'config', 'pick_place.rviz')

    with open(urdf_path, 'r', encoding='utf-8') as f:
        robot_description = f.read()

    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Abrir RViz2 automaticamente com a configuração da cena.',
    )
    auto_loop_arg = DeclareLaunchArgument(
        'auto_loop',
        default_value='true',
        description='Repetir automaticamente o ciclo de pick-and-place.',
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}],
    )

    ik_solver = Node(
        package='pick_place_demo',
        executable='ik_solver_node',
        name='ik_solver_node',
        output='screen',
    )

    pick_place = Node(
        package='pick_place_demo',
        executable='pick_place_node',
        name='pick_place_node',
        output='screen',
        parameters=[{'auto_loop': LaunchConfiguration('auto_loop')}],
    )

    scene = Node(
        package='pick_place_demo',
        executable='scene_node',
        name='scene_node',
        output='screen',
    )

    monitor = Node(
        package='pick_place_demo',
        executable='joint_state_monitor',
        name='joint_state_monitor',
        output='screen',
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )

    return LaunchDescription([
        use_rviz_arg,
        auto_loop_arg,
        robot_state_publisher,
        ik_solver,
        pick_place,
        scene,
        monitor,
        rviz,
    ])
