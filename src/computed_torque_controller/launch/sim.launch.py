#!/usr/bin/env python3

import math
import os
import shlex

import xacro

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, LogInfo, OpaqueFunction,
    RegisterEventHandler, SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _gazebo(context, world_path):
    # Resolve the packaged world by absolute path, including the command used
    # by older README copies. Explicit paths to other worlds pass through.
    args = shlex.split(LaunchConfiguration('gz_args').perform(context))
    aliases = {'ctc_world.sdf', 'empty.sdf'}
    uses_ctc_world = any(arg in aliases for arg in args)
    args = [world_path if arg in aliases else arg for arg in args]
    actions = []
    if uses_ctc_world:
        actions.append(LogInfo(msg=f'CTC world: {world_path} (gravity 0 0 -9.81 m/s²)'))
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])
        ),
        launch_arguments={'gz_args': shlex.join(args)}.items(),
    ))
    return actions


def _robot_nodes(context):
    config_path = os.path.abspath(LaunchConfiguration('config').perform(context))
    xacro_path = os.path.join(
        get_package_share_directory('franka_gazebo_bringup'),
        'urdf',
        'franka_arm.gazebo.xacro',
    )
    document = xacro.process_file(
        xacro_path,
        mappings={
            'robot_type': 'fr3',
            'hand': 'false',
            'ee_id': 'franka_hand',
            'gazebo_effort': 'true',
        },
    )
    friction = LaunchConfiguration('joint_friction').perform(context)
    if friction != 'original':
        coefficient = float(friction)
        if not math.isfinite(coefficient) or coefficient < 0.0:
            raise ValueError('joint_friction must be a nonnegative Nm value or original')
        arm_joints = {f'fr3_joint{i}' for i in range(1, 8)}
        for joint in document.documentElement.childNodes:
            if (joint.nodeType == joint.ELEMENT_NODE and joint.tagName == 'joint'
                    and joint.getAttribute('name') in arm_joints):
                dynamics, = joint.getElementsByTagName('dynamics')
                dynamics.setAttribute('friction', str(coefficient))

    # Keep the upstream xacro untouched while making the embedded gz_ros2_control
    # manager load this package's controller type and parameters.
    parameter_elements = document.getElementsByTagName('parameters')
    if len(parameter_elements) != 1:
        raise RuntimeError('Expected exactly one gz_ros2_control <parameters> element')
    element = parameter_elements[0]
    while element.firstChild:
        element.removeChild(element.firstChild)
    element.appendChild(document.createTextNode(config_path))

    description = {'robot_description': document.toxml(), 'use_sim_time': True}
    return [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[description],
            output='both',
        )
    ]


def generate_launch_description():
    package_share = get_package_share_directory('computed_torque_controller')
    default_config = os.path.join(package_share, 'config', 'computed_torque_controller.yaml')
    controller_config = LaunchConfiguration('config')
    rviz_config = os.path.join(package_share, 'rviz', 'computed_torque.rviz')

    mode = LaunchConfiguration('mode')
    rviz = LaunchConfiguration('rviz')
    world_path = os.path.join(package_share, 'worlds', 'ctc_world.sdf')

    resource_paths = [os.path.dirname(get_package_share_directory('franka_description'))]
    if os.environ.get('GZ_SIM_RESOURCE_PATH'):
        resource_paths.append(os.environ['GZ_SIM_RESOURCE_PATH'])

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-name', 'ctc_fr3', '-topic', '/robot_description'],
        output='screen',
    )
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen',
    )
    spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            '--controller-manager-timeout', '45',
            '--switch-timeout', '20',
            '--controller', 'joint_state_broadcaster',
            '--controller', 'computed_torque_controller',
            '--param-file', controller_config,
            '--controller-ros-args', ['--ros-args -p control_mode:=', mode],
        ],
        output='screen',
    )
    visualizer = Node(
        package='computed_torque_controller',
        executable='trajectory_visualizer.py',
        name='computed_torque_trajectory_visualizer',
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(rviz),
        output='screen',
    )
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(rviz),
        output='screen',
    )

    def on_spawn_exit(event, _context):
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason='Failed to spawn the Gazebo FR3'))]
        return [spawner]

    def on_spawner_exit(event, _context):
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason='Failed to activate the simulation controllers'))]
        return []

    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=default_config),
        DeclareLaunchArgument('joint_friction', default_value='0.0',
                              description='Simulated joint stiction in Nm, or original'),
        DeclareLaunchArgument(
            'mode',
            default_value='ctc',
            choices=['pd', 'pd_g', 'inverse_dynamics_ff', 'ctc'],
            description='pd | pd_g | inverse_dynamics_ff | ctc',
        ),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument(
            'gz_args',
            default_value='-r ctc_world.sdf',
            description='Gazebo Sim arguments. Bare ctc_world.sdf and empty.sdf select the CTC world.',
        ),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.pathsep.join(resource_paths)),
        OpaqueFunction(function=_gazebo, args=[world_path]),
        OpaqueFunction(function=_robot_nodes),
        bridge,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=on_spawn_exit)),
        RegisterEventHandler(OnProcessExit(target_action=spawner, on_exit=on_spawner_exit)),
        spawn,
        visualizer,
        rviz_node,
    ])
