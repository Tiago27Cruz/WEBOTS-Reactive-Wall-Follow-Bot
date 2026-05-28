from abc import ABC, abstractmethod
import math
import sys
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from .State import State
from .Config import Config
from .PD import PD
import numpy as np
from datetime import datetime
import matplotlib.pyplot as plt
import os

class Controller(Node, ABC):
    def __init__(self, name: str):
        super().__init__(name)
        self.init_ros2_params()
        self.init_variables()
        self.init_trajectory_tracking()
    
    def init_ros2_params(self) -> None:
        self.declare_parameter('twist_channel_name', '/cmd_vel')
        self.declare_parameter('lidar_channel_name', '/scan')
        self.declare_parameter('odom_channel_name', '/odom')
        twist_channel_name : str = self.get_parameter('twist_channel_name').get_parameter_value().string_value
        lidar_channel_name : str = self.get_parameter('lidar_channel_name').get_parameter_value().string_value
        odom_channel_name : str = self.get_parameter('odom_channel_name').get_parameter_value().string_value

        self.get_logger().info(f"Twist topic: {twist_channel_name}")
        self.get_logger().info(f"Lidar topic: {lidar_channel_name}")
        self.get_logger().info(f"Odom topic: {odom_channel_name}")

        self.__twist_pub = self.create_publisher(msg_type=TwistStamped, topic=twist_channel_name, qos_profile=Config.QUEUE_SIZE)
        self.create_subscription(LaserScan, lidar_channel_name, self.lidar_callback, qos_profile=Config.QUEUE_SIZE)
        self.create_subscription(Odometry, odom_channel_name, self.odom_callback, qos_profile=Config.QUEUE_SIZE)
        self.create_timer(Config.TIMER_PERIOD, self.timer_callback)

    def init_variables(self) -> None:
        self._right_distance: float = float('inf')
        self._front_distance: float = float('inf')
        self._closest_distance: float = float('inf')
        self._closest_angle: float = 0.0
        self.state = State.FIND_WALL
        self.previous_time = 0.0
        self._wait_time = Config.CORRECT_POSITION_ROTATION_TIME
        time = self.get_clock().now().nanoseconds
        self._pd_controller: PD = PD(
            previous_time=time,
            Kp=Config.PROPORTIONAL_GAIN,
            Kd=Config.DERIVATIVE_GAIN,
            Ki=Config.INTEGRAL_GAIN
        )

    def init_trajectory_tracking(self) -> None:
        self.trajectory_data = {
            'x': [],
            'y': [],
            'timestamp': [],
            'velocity': [],
            'angular_velocity': []
        }
        self.current_position = {'x': 0.0, 'y': 0.0}
        self.current_velocity = {'linear': 0.0, 'angular': 0.0}

    def lidar_callback(self, msg : LaserScan) -> None:
        # Find valid ranges (not inf or nan)
        valid_ranges = [(i, r) for i, r in enumerate(msg.ranges) if not math.isinf(r) and not math.isnan(r)]

        if not valid_ranges:
            #self.get_logger().error("No valid lidar readings detected!")
            return
        self.process_lidar_data(msg, valid_ranges)
        self.handle_back_readings(msg)

    def normalize_angle(self, angle: float) -> float:
        """
            Normalize an angle to the range [-π, π].
        """
        angle = angle % (2 * math.pi)
        if angle > math.pi:
            angle -= 2 * math.pi
        elif angle < -math.pi:
            angle += 2*math.pi
        return angle

    def process_lidar_data(self, msg: LaserScan, valid_ranges: list[tuple[int, float]]) -> None:
        self._right_distance = float('inf')
        self._front_distance = float('inf')
        
        self._closest_distance = float('inf')
        self._closest_angle = 0.0

        front_readings = []
        right_readings = []

        for i, r in valid_ranges:
            angle = self.normalize_angle(msg.angle_min + i * msg.angle_increment)

            # Closest point detection
            if r < self._closest_distance:
                self._closest_distance = r
                self._closest_angle = angle
                
            # Right side readings (80° to 100° to the right)
            if -math.pi/2 - math.pi/9 <= angle <= -math.pi/2 + math.pi/9:
                right_readings.append(r)
            
            # Front readings (within 30° of front)
            if -math.pi/6 <= angle <= math.pi/6:
                front_readings.append(r)

        # Calculate average right distance and minimum front distance
        if right_readings:
            self._right_distance = min(right_readings)
        if front_readings:
            self._front_distance = min(front_readings)
        #else:
         #   self._back_distance = float('inf')

    def clamp_value(self, value: float, minimum: float, maximum: float) -> float:
        return min(max(minimum, value), maximum)

    def odom_callback(self, msg: Odometry) -> None:
        self.current_position['x'] = msg.pose.pose.position.x
        self.current_position['y'] = msg.pose.pose.position.y

        self.trajectory_data['x'].append(self.current_position['x'])
        self.trajectory_data['y'].append(self.current_position['y'])
        self.trajectory_data['timestamp'].append(self.get_clock().now().nanoseconds / 1e9)
        self.trajectory_data['velocity'].append(abs(self.current_velocity['linear']))
        self.trajectory_data['angular_velocity'].append(abs(self.current_velocity['angular']))

    def send_twist_msg(self, vel: float = 0.0, omega: float = 0.0) -> None:
        """
        Sends a TwistStamped message based on the current state and sensor readings.
        """
        twist_stamped = TwistStamped()
        twist_stamped.header.stamp = self.get_clock().now().to_msg()
        twist_stamped.header.frame_id = "base_link"

        twist_stamped.twist.linear.x = vel
        twist_stamped.twist.angular.z = omega

        # Publish the TwistStamped message
        self.__twist_pub.publish(twist_stamped)

    def get_clamped_velocities(self, V: float, W: float) -> tuple[float, float]:
        L: float = Config.WHEEL_SEPERATION * Config.WHEEL_SEPERATION_MULTIPLIER

        V_L: float = V - (W*L/2)
        V_R: float = V + (W*L/2)

        denominator: float = max(abs(V_L), abs(V_R))
        nominator: float = Config.MAX_VELOCITY * Config.WHEEL_RADIUS
        if denominator != 0.0:
            scale_factor: float = min(nominator/denominator, 1)
            V *= scale_factor
            W *= scale_factor

        return V, W

    def timer_callback(self) -> None:
        self.update_state()
        vel, omega = self.compute_vw()
        vel, omega = self.get_clamped_velocities(vel, omega)

        self.current_velocity['linear'] = vel
        self.current_velocity['angular'] = omega

        self.send_twist_msg(vel, omega)

    def save_trajectory_plot(self, filename: str = None) -> None:
        """Save trajectory plot with velocity-based circle sizes"""
        if len(self.trajectory_data['x']) < 2:
            self.get_logger().warning("Not enough trajectory data to plot")
            return
        folder_path: str = "results"
        if filename is None:
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            filename = f"trajectory_{self.get_name().lower()}_{timestamp}.png"
        
        fig, ax = plt.subplots(figsize=(12, 8))
        
        x_data = np.array(self.trajectory_data['x'])
        y_data = np.array(self.trajectory_data['y'])
        vel_data = np.array(self.trajectory_data['velocity'])
        total_points = len(x_data)

        if total_points > Config.MAX_PLOT_POINTS:
            bins = np.linspace(0, total_points, Config.MAX_PLOT_POINTS+ 1, dtype=int)
            x_coords = np.array([x_data[bins[i]:bins[i+1]].mean() for i in range(Config.MAX_PLOT_POINTS)])
            y_coords = np.array([y_data[bins[i]:bins[i+1]].mean() for i in range(Config.MAX_PLOT_POINTS)]) 
            velocities = np.array([vel_data[bins[i]:bins[i+1]].mean() for i in range(Config.MAX_PLOT_POINTS)])
        else:
            x_coords, y_coords, velocities = x_data, y_data, vel_data

        
        # Normalize velocities for circle sizes (scale between 10 and 200)
        if velocities.max() > 0:
            normalized_sizes = 10 + (velocities / velocities.max()) * 190
        else:
            normalized_sizes = np.full_like(velocities, 20)
        
        # Create scatter plot with velocity-based sizes
        scatter = ax.scatter(x_coords, y_coords, s=normalized_sizes, 
                           c=velocities, cmap='viridis', alpha=0.7, 
                           edgecolors='black', linewidth=0.5)
        
        # Plot trajectory line
        ax.plot(x_coords, y_coords, 'r-', alpha=0.5, linewidth=1)
        
        # Mark start and end points
        ax.scatter(x_coords[0], y_coords[0], s=200, c='green', 
                  marker='s', label='Start', edgecolors='black')
        ax.scatter(x_coords[-1], y_coords[-1], s=200, c='red', 
                  marker='X', label='End', edgecolors='black')
        
        # Add colorbar for velocity
        colorbar = plt.colorbar(scatter, ax=ax)
        colorbar.set_label('Linear Velocity (m/s)', rotation=270, labelpad=20)
        
        # Labels and title
        ax.set_xlabel('X Position (m)')
        ax.set_ylabel('Y Position (m)')
        ax.set_title(f'{self.get_name()} Robot Trajectory\n(Circle size proportional to velocity)')
        ax.legend()
        ax.grid(True, alpha=0.3)
        ax.set_aspect('equal', adjustable='box')
        
        # Save the plot
        plt.tight_layout()
        plt.savefig(os.path.join(folder_path, filename), dpi=300, bbox_inches='tight')
        plt.close()
        
        self.get_logger().info(f"Trajectory plot saved as: {filename}")

    # Common Update State methods

    def us_find_wall(self):
        if self._right_distance < Config.MIN_WALL_DETECTION_DIST:
            self.state = State.GO_TO_WALL
            #self.get_logger().info(f"{self.get_name()} | Transition to GO_TO_WALL")
    
    def us_go_to_wall(self):
        if self._front_distance <= Config.DESIRED_WALL_DISTANCE:
            self.state = State.CORRECT_POSITION
            self.previous_time = self.get_clock().now().nanoseconds
            #self.get_logger().info(f"{self.get_name()} | Transition to CORRECT_POSITION")

    @abstractmethod
    def update_state(self) -> None:
        pass

    @abstractmethod
    def compute_vw(self) -> tuple[float, float]:
        pass

    @abstractmethod
    def handle_back_readings(self, msg: LaserScan) -> None:
        pass




