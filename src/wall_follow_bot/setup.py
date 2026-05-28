from setuptools import find_packages, setup

package_name : str = "wall_follow_bot"


setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/' + package_name + '/launch', ['launch/launch.py']),
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name + '/resource', [
            'resource/turtlebot_webots.urdf',
            'resource/ros2control.yml',
            'resource/config.yml'
        ]),
        ('share/' + package_name + '/worlds', [
            'worlds/turtlebot3_burger_example.wbt', 'worlds/.turtlebot3_burger_example.wbproj', 'worlds/empty_room.wbt'
        ]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'launch'],
    zip_safe=True,
    maintainer='up202108732',
    maintainer_email='up202108732@fe.up.pt',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'launch.frontend.launch_extension': [
            "launch_ros = launch_ros"
        ],
        'console_scripts': [
            "GuestController = " + package_name + ".GuestController:main",
            "HostController = " + package_name + ".HostController:main"
        ],
    },
)
