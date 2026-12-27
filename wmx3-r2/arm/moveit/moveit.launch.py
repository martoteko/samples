"""Start MoveIt 2 (move_group) for the bare CR3A. Run "./launch.sh arm" first.

Usage: ros2 launch arm/moveit/moveit.launch.py
"""
from pathlib import Path

import xacro
from launch import LaunchDescription
from launch_ros.actions import Node

HERE = Path(__file__).parent
JOINTS = [f'joint{i}' for i in range(1, 7)]
# The limits in joint_limits.yaml of movensys-manipulator: 2 rad/s and 2 rad/s^2.
LIMITS = {joint: {'has_velocity_limits': True, 'max_velocity': 2.0, 'has_acceleration_limits': True, 'max_acceleration': 2.0} for joint in JOINTS}


def generate_launch_description():
    return LaunchDescription([Node(package='moveit_ros_move_group', executable='move_group', output='screen', parameters=[{
        'robot_description': xacro.process_file(HERE / 'cr3a.urdf.xacro').toxml(),
        'robot_description_semantic': (HERE / 'cr3a.srdf').read_text(),
        'robot_description_kinematics': {'arm': {'kinematics_solver': 'kdl_kinematics_plugin/KDLKinematicsPlugin'}},
        'robot_description_planning': {'joint_limits': LIMITS},
        'planning_pipelines': ['ompl'],
        'default_planning_pipeline': 'ompl',
        'ompl': {
            'planning_plugins': ['ompl_interface/OMPLPlanner'],
            'request_adapters': [f'default_planning_request_adapters/{name}' for name in (
                'ResolveConstraintFrames', 'ValidateWorkspaceBounds', 'CheckStartStateBounds', 'CheckStartStateCollision')],
            'response_adapters': [f'default_planning_response_adapters/{name}' for name in (
                'AddTimeOptimalParameterization', 'ValidateSolution')],
        },
        # Send the trajectories to WMX R2.
        'moveit_controller_manager': 'moveit_simple_controller_manager/MoveItSimpleControllerManager',
        'moveit_simple_controller_manager': {
            'controller_names': ['movensys_manipulator_arm_controller'],
            'movensys_manipulator_arm_controller': {
                'action_ns': 'follow_joint_trajectory', 'type': 'FollowJointTrajectory', 'default': True, 'joints': JOINTS},
        },
        'publish_planning_scene': True,
        'publish_geometry_updates': True,
        'publish_state_updates': True,
    }])])
