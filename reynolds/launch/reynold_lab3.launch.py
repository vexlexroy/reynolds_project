
import os
from ament_index_python import get_package_share_directory
from launch_ros.substitutions import FindPackageShare
import yaml

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    
    # package_share = FindPackageShare('reynolds').perform(context)
    # config_path = os.path.join(package_share, 'launch', 'params.yaml')
    # with open(config_path, 'r') as stream:
    #     config = yaml.safe_load(stream)
    
    # robots_launch = os.path.join(
    #     get_package_share_directory('sphero_stage'),
    #     'launch',
    #     'start.launch.py'
    # )
    
    # robots_launch = os.path.join(
    #         get_package_share_directory('stage_ros2'),
    #         'launch',
    #         'stage.launch.py'
    # )
    
    perspective = os.path.join(get_package_share_directory('reynolds'), 'launch', 'boid_speed_lab2.perspective')
    
    ids = range(0,4) # num of robots
    turning = False # if it uses turning logic
    
    
    return LaunchDescription([
        *[Node(
            package='reynolds',
            executable='boid_calculator_decent',
            name=f'boid_calculator_decent_{i}',
            output='screen',
            parameters=[{
                'id' : i,
                'coefs': [1.5, 0.2, 1.5, 0.5, 0.4], # sep, al, coh, obst, goal
                'mass': 13.5,
                'is_turning': turning,
                'max_linear': 0.1, # +- max in sliding mode
                'min_linear': 0.0, # only in turning mode
                'max_acceleration' : 0.5, 
                'max_angular': 1.5*3.14,
                'turn_rate' : 3.5, # not in use??
                'pririty': ['sep/obs','coh','ali','goal'],
            }],
            remappings=[
                (f'robot_{i}/neigbors', f'/herover_{i+1}/neighbors'), # /cf_{i}/neighbors | /herover_{i}/neighbors |
                (f'robot_{i}/odom', f'herover_{i+1}/odom'), # /cf_{i}/odom | /herover_{i}/odom |
                (f'robot_{i}/cmd_vel', f'/herover_{i+1}/cmd_vel'),   # /cf_{i}/cmd_velocity_world | /herover_{i}/cmd_vel |
            ]
        ) for i in ids],
        
        Node(
            package='reynolds',
            executable='neighbor_alocator',
            name='neighbor_alocator',
            output='screen',
            parameters=[{
                'spheroID' : ids,
                'fov' : 360.0,
                'max_distance' : 2.0,
                'is_turning': turning,
            }],
            remappings=[
                (f'robot_{i}/neigbors', f'/herover_{i+1}/neighbors') # /cf_{i}/neighbors | /herover_{i}/neighbors |
                for i in ids
            ] + [
                (f'robot_{i}/odom', f'/herover_{i+1}/odom') # /cf_{i}/odom | /herover_{i}/odom |
                for i in ids
            ] + [
                ('/robot_avg/odom', '/robot_avg/odom'),
                ('robot_all/accels/x', 'robot_all/accels/x'),
                ('robot_all/accels/y', 'robot_all/accels/y'),
                ('robot_all/accels/w', 'robot_all/accels/w'),
                ('robot_avg/acc', 'robot_avg/acc'),
                ('robot_avg/twist', 'robot_avg/twist'),
                ('robot_avg/eta','robot_avg/eta'),
                ('/map','/projected_map'),
            ]
        ),
        
        Node(
            package='reynolds',
            executable='goal_point_selector',
            name='goal_point_selector',
            output='screen',
            parameters=[{
                'path_l': 60, # controls how long does it save path for for plot
            }],
            remappings =[
                ('/map','/projected_map')
            ]
        ),
        
        # IncludeLaunchDescription( # launch for lab2
        #             PythonLaunchDescriptionSource(robots_launch)
        #         ),
        
        # Node(
        #     package='rqt_gui',
        #     executable='rqt_gui',
        #     name='rqt',
        #     arguments=['--perspective-file', perspective],
        # )
    ])