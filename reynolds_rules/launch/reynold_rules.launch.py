import os

from ament_index_python import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

NUM_ROBOTS = 10


def generate_launch_description():
    # (name in code, new name) - edit the right side
    remappings = [
        ('/map', '/map'),
        ('/goal_pose', '/goal_pose'),

        ('acceleration_separation_robot_0', 'acceleration_separation_robot_0'),
        ('acceleration_alignment_robot_0', 'acceleration_alignment_robot_0'),
        ('acceleration_cohesion_robot_0', 'acceleration_cohesion_robot_0'),
        ('acceleration_total_robot_0', 'acceleration_total_robot_0'),

        ('acceleration_separation_robot_1', 'acceleration_separation_robot_1'),
        ('acceleration_alignment_robot_1', 'acceleration_alignment_robot_1'),
        ('acceleration_cohesion_robot_1', 'acceleration_cohesion_robot_1'),
        ('acceleration_total_robot_1', 'acceleration_total_robot_1'),
    ]

    for i in range(NUM_ROBOTS):
        remappings += [
            (f'/robot_{i}/odom', f'/herover_{i+1}/odom'),
            (f'/robot_{i}/cmd_vel', f'/herover_{i+1}/cmd_vel'),
        ]
        
    perspective = os.path.join(get_package_share_directory('reynolds'), 'launch', 'boid_speed_lab3.perspective')


    return LaunchDescription([
        Node(
            package='reynolds_rules',
            executable='reynolds_node',
            name='reynolds_node',
            output='screen',
            remappings=remappings,
            parameters=[{
                'use_sim_time': False,
                'num_robots': NUM_ROBOTS,
                'FOV': 360.0,
                'neighbour_radius': 0.5,
                # separation, alignment, cohesion, navigation, obstacle
                'weights': [1.0, 1.0, 1.0, 1.0, 1.0],
                'max_acceleration': 0.5,
                'max_velocity': 0.1,
                'R': 3.0,
                'clearance': 0.5,
                'clearance_penalty': 5.0,
                'lookahead': 0.5,
            }],
        ),
        
        Node(
            package='rqt_gui',
            executable='rqt_gui',
            name='rqt',
            arguments=['--perspective-file', perspective],
        ),
    ])