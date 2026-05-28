#!/usr/bin/env python

import os
import yaml
import time
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
from launch import LaunchDescription
from launch.actions import RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions.path_join_substitution import PathJoinSubstitution
from launch_ros.actions import Node
from webots_ros2_driver.webots_launcher import WebotsLauncher
from ament_index_python.packages import get_package_share_directory
from webots_ros2_driver.wait_for_controller_connection import WaitForControllerConnection
from webots_ros2_driver.webots_controller import WebotsController
import launch.logging
from launch.actions import TimerAction


def delete_robots_from_world(file_path : str) -> None:
    with open(file_path, "r") as file:
        content = file.readlines()

    remove_index = None
    for index, line in enumerate(content):
        if "TurtleBot3Burger {" in line:
            remove_index = index
            break

    if remove_index:
        content = content[:remove_index]

    with open(file_path, "w") as file:
        file.writelines(content)

def add_robot_to_world(file_path : str, robot_name : str, x : float, y : float, z : float) -> None:
    robot_spawn_text : str = f"""
TurtleBot3Burger {{
    name "{robot_name}"
    translation {x} {y} {z}
    rotation 0.0016188 -0.00139548 0.999998 1.73032
    controller "<extern>"
    controllerArgs [ "" ]
    extensionSlot [
        Solid {{ name "imu_link" }}
        InertialUnit {{ name "inertial_unit" }}
        RobotisLds01 {{ }}
    ]
}}"""

    with open(file_path, 'a') as file:
        file.write(robot_spawn_text)



def create_control_file(file_path : str, new_namespace : str):
    with open(file_path, "r") as file:
        content = yaml.safe_load(file)

    new_content = {}

    for key, value in content.items():
        if "TurtleBot" in key:
            splitted_key : list[str] = key.split("/")
            new_key : str = "/" + new_namespace + "/" + splitted_key[-1]
            new_content[new_key] = value
        else:
            new_content[key] = value

    new_file_path : str = file_path[:len(file_path)-4] + "_" + new_namespace + ".yml"
    if not os.path.exists(new_file_path):
        with open(new_file_path, "w") as file:
            yaml.dump(new_content, file, sort_keys=False)
    return new_file_path
    

def create_turtlebot(package_dir : str, package_name : str, namespace : str, isGuest : bool, robot_spawn_time : float) -> tuple[Node, TimerAction, WaitForControllerConnection]:

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        namespace=namespace,
        parameters=[{
            'robot_description': f'<robot name=""><link name=""/></robot>'
        }],
    )

        
    controller_manager_timeout = ['--controller-manager-timeout', '100']
    controller_manager_prefix = 'python.exe' if os.name == 'nt' else ''

    diffdrive_controller_spawner = Node(
        name=f"diffdrive_controller_spawner_{namespace}",
        package='controller_manager',
        executable='spawner',
        output='screen',
        namespace=namespace,
        prefix=controller_manager_prefix,
        arguments=['diffdrive_controller'] + controller_manager_timeout
    )

    joint_state_broadcaster_spawner = Node(
        name=f"joint_state_broadcaster_spawner_{namespace}",
        package='controller_manager',
        executable='spawner',
        output='screen',
        namespace=namespace,
        prefix=controller_manager_prefix,
        arguments=['joint_state_broadcaster'] + controller_manager_timeout
    )

    robot_description_path = os.path.join(package_dir, 'resource', 'turtlebot_webots.urdf')
    ros2_control_params = os.path.join(package_dir, 'resource', 'ros2control.yml')
    ros2_control_params = create_control_file(file_path=ros2_control_params, new_namespace=namespace)
    use_sim_time = LaunchConfiguration('use_sim_time', default=True)
    use_twist_stamped = 'ROS_DISTRO' in os.environ and (os.environ['ROS_DISTRO'] in ['rolling', 'jazzy', 'kilted'])
    twist_channel_name = f'/{namespace}/cmd_vel'
    lidar_channel_name = f'/{namespace}/scan'
    odom_channel_name = f'/{namespace}/odom'
    if use_twist_stamped:
        mappings = [(f'/{namespace}/diffdrive_controller/cmd_vel', twist_channel_name), (f'/{namespace}/diffdrive_controller/odom', odom_channel_name), ('/scan', lidar_channel_name), ('/imu', f'/{namespace}/imu')]
    else:
        mappings = [(f'/{namespace}/diffdrive_controller/cmd_vel_unstamped', twist_channel_name), (f'/{namespace}/diffdrive_controller/odom', odom_channel_name), ('/scan', lidar_channel_name), ('/imu', f'/{namespace}/imu')]

    turtlebot_driver = WebotsController(
        robot_name=f"Burger{namespace}",
        namespace=namespace,
        parameters=[
            {'robot_description': robot_description_path,
             'use_sim_time': use_sim_time,
             'set_robot_state_publisher': True},
            ros2_control_params
        ],
        remappings=mappings,
        respawn=False
    )
    if isGuest:
        controller = Node(
            package=package_name,
            executable="GuestController",
            namespace=namespace,
            name=f"Control{namespace}",
            parameters=[{'twist_channel_name': twist_channel_name, 'lidar_channel_name': lidar_channel_name, 'odom_channel_name': odom_channel_name}]
        )
    else:
        controller = Node(
            package=package_name,
            executable="HostController",
            namespace=namespace,
            name=f"Control{namespace}",
            parameters=[{'twist_channel_name': twist_channel_name, 'lidar_channel_name': lidar_channel_name, 'odom_channel_name': odom_channel_name}]
        )

    ros_control_spawners = [diffdrive_controller_spawner, joint_state_broadcaster_spawner, controller]

    waiting_nodes = WaitForControllerConnection(
        target_driver=turtlebot_driver,
        nodes_to_start=ros_control_spawners
    )


    delayed_driver = TimerAction( 
        period=robot_spawn_time, 
        actions=[turtlebot_driver]
    )

    return (robot_state_publisher, delayed_driver, waiting_nodes)

def read_config(file_path: str) -> tuple[int, float, dict]:
    with open(file_path, 'r') as file:
        data = yaml.safe_load(file)

    num_robots : int = data.get('num_robots', 0)
    launch.logging.get_logger().info(num_robots)
    robot_pos : dict = {}
    
    guest_robot : dict = data.get('guest_robot', {})
    launch.logging.get_logger().info(guest_robot)
    if len(guest_robot) > 0:
        guest_robot_pos = (guest_robot['x'], guest_robot['y'])
        robot_pos[1] = guest_robot_pos
        
    
    host_robots : dict = data.get('host_robots', {})
    launch.logging.get_logger().info(host_robots)
    if len(host_robots) > 0:
        id = 2
        for name, pos in host_robots.items():
            host_robot_pos = (pos['x'], pos['y'])
            robot_pos[id] = host_robot_pos
            id += 1

    robot_spawn_times : list = data.get('robot_spawn_times', [])
    launch.logging.get_logger().info(robot_spawn_times)
    if num_robots < len(robot_spawn_times):
        robot_spawn_time : float = robot_spawn_times[num_robots-1]
    launch.logging.get_logger().info(f"Robot spawn time: {robot_spawn_time}")
 
    return num_robots, robot_spawn_time, robot_pos

def generate_launch_description():
    package_name : str = "wall_follow_bot" 
    package_dir : str = get_package_share_directory(package_name=package_name)

    world = LaunchConfiguration('world')
    mode = LaunchConfiguration('mode')
    world_path : str = os.path.join(package_dir, 'worlds', "empty_room.wbt")

    webots = WebotsLauncher(
        world=PathJoinSubstitution([package_dir, 'worlds', world]),
        mode=mode,
        ros2_supervisor=True
    )

    delete_robots_from_world(file_path=world_path)
    num_turtlebots, robot_spawn_time, robot_pos = read_config(file_path=os.path.join(package_dir, 'resource', 'config.yml'))
    turtlebots : list = []

    for i in range(1, num_turtlebots+1):
        robot_namespace : str = f"TurtleBot{i}"
        robot_name : str = f"Burger{robot_namespace}"
        turtlebot = create_turtlebot(
            package_dir=package_dir,
            package_name=package_name,
            namespace=robot_namespace,
            isGuest=i == 1,
            robot_spawn_time=robot_spawn_time
        ) 
        pos = robot_pos[i]
        add_robot_to_world(file_path=world_path, robot_name=robot_name, x=pos[0], y=pos[1], z=0)
        turtlebots.append(turtlebot)




    launch_nodes = [
        DeclareLaunchArgument(
            name='world',
            default_value='empty_room.wbt',
            description='Choose one of the world files from `/webots_ros2_turtlebot/world` directory'
        ),
        DeclareLaunchArgument(
            name='mode',
            default_value='realtime',
            description='Webots startup mode'
        ),
        webots,
        webots._supervisor,
    ]

    for turtlebot_publisher, turtlebot_driver, turtlebot_nodes in turtlebots:
        launch_nodes.append(turtlebot_publisher)
        launch_nodes.append(turtlebot_driver)
        launch_nodes.append(turtlebot_nodes)


    launch_nodes.append(
        RegisterEventHandler(
            OnProcessExit(
                target_action=webots,
                on_exit=[
                    EmitEvent(event=Shutdown())
                ],
            )
        )
    )

    return LaunchDescription(initial_entities=launch_nodes)



