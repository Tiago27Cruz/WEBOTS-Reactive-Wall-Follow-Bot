#!/usr/bin/env python
import rclpy
import math
from sensor_msgs.msg import LaserScan
from .State import State
from .Config import Config
from .Controller import Controller
import random


class GuestController(Controller):
    def __init__(self):
        super().__init__("Guest")
        self.random_frequency = Config.SINUSOIDAL_FREQUENCY * random.random() + 0.1

    def compute_vw(self) -> tuple[float, float]:
        """
        Computes the linear and angular velocities based on the current state
        """
        match self.state:
            case State.FIND_WALL:
                return State.vw_find_wall(self._front_distance)
            
            case State.GO_TO_WALL:
                return State.vw_go_to_wall(self._front_distance, self._closest_distance, self._closest_angle)
            
            case State.CORRECT_POSITION:
                v, w = State.vw_correct_position(self.previous_time, self.get_clock().now().nanoseconds, self._wait_time)
                if w == 0.0:
                    self.state = State.FOLLOW_WALL
                    self._wait_time = Config.CORRECT_POSITION_ROTATION_TIME_AFTER_LOOSING_WALL

                return v, w
            
            case State.FOLLOW_WALL:
                #if self._front_distance < Config.FRONT_OBSTACLE_THRESHOLD:
                 #   return , 0.0
                
                error = Config.DESIRED_WALL_DISTANCE - self._right_distance
                current_time = self.get_clock().now().nanoseconds
                P, D = self._pd_controller.computePD(error, current_time)
                omega = P + D
                #omega = self.clamp_value(omega, -Config.MAX_OMEGA, Config.MAX_OMEGA)
                #if abs(omega) < Config.OMEGA_ERROR:
                 #   omega = 0.0
                amplitude = Config.DEFAULT_VELOCITY - Config.VELOCITY_GAIN * abs(error)
                time_in_seconds = current_time / 1e9
                vel = amplitude * ( (0.6 if Config.GO_BACK else 1) + math.sin(2 * math.pi * self.random_frequency * time_in_seconds)) / 2
                return vel, omega
            
            case _:
                #self.get_logger().error("Unknown state while computing velocities!")
                return 0.0, 0.0

    def update_state(self) -> None:
        match self.state:
            case State.FIND_WALL:
                self.us_find_wall()
            case State.GO_TO_WALL:
                self.us_go_to_wall()

            case State.FOLLOW_WALL:
                if self._right_distance > 3 * Config.DESIRED_WALL_DISTANCE:
                    self.state = State.FIND_WALL
                    #self.get_logger().info("GUEST | Wall lost - Transition to FIND_WALL")

    def handle_back_readings(self, msg: LaserScan) -> None:
        pass


#Instead of running executable directly you can colcon build and run it from build folder
def main(args=None):
    rclpy.init(args=args)
    controller : GuestController = GuestController()
    try: 
        rclpy.spin(node=controller)
    except (KeyboardInterrupt, SystemExit):
        controller.get_logger().info("Shutting down controller...")
    finally:
        controller.save_trajectory_plot()
        controller.destroy_node()
        rclpy.shutdown()
        controller.get_logger().info("Controller shut down successfully. Goodbye")


#In case you want to run the executable directly
if __name__ == "__main__":
    main()
