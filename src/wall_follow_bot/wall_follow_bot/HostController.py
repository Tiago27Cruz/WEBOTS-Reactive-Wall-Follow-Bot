#!/usr/bin/env python
import rclpy
import math
from sensor_msgs.msg import LaserScan
from .State import State
from .PD import PD
from .Config import Config
from .Controller import Controller
import numpy as np


class HostController(Controller):
    def __init__(self):
        super().__init__("Host")
        self._back_distance: float = float('inf')

        time = self.get_clock().now().nanoseconds

        self.__pd_controller_velocity: PD = PD(
            previous_time=time,
            Kp=Config.PROPORTIONAL_GAIN_WAIT,
            Kd=Config.DERIVATIVE_GAIN_WAIT,
            Ki=Config.INTEGRAL_GAIN_WAIT
        )

    def isDiscontinuous(self, readings) -> bool:
        """
        Checks if there are discontinuities in the back readings.
        A discontinuity exists when a robot is behind the host. The back readings will find a wall, normally at 0.53 distance, then a sudden jump to infinity (likely).
        If there is a robot behind, it will also find another that shouldn't be there with similar distance. 
            For example: [0.529, 0.530, 0.531, inf, inf, inf, 0.41, 0.40, 0.41]
        Returns: bool: True if discontinuity is found, False otherwise
        """
        # find  object , inf , obj pattern
        foundInf = False
        foundObj = False
        validRanges = []
        for r in readings:
            if math.isnan(r):
                continue

            if r > Config.DESIRED_WALL_DISTANCE + 0.2:
                r = float('inf')
            
            validRanges.append(r)

            if math.isinf(r):
                if foundObj: # If this is finding inf before finding an obj, it doesn't matter as we want two objects separated by inf
                    foundInf = True
            else:
                if foundInf and foundObj:
                    #self.get_logger().info("HOST | Found obj inf obj pattern")
                    return True
                if r <= Config.DESIRED_WALL_DISTANCE + 0.2:
                    foundObj = True

        nparray = np.array(validRanges)
        if nparray.size == 0:
            return False
        #remove infs and nans
        nparray = nparray[np.isfinite(nparray)]
        if nparray.size == 0:
            return False
        
        differences = abs(np.diff(nparray))
        return bool(np.any(differences > Config.BACK_DISCONTINUITY_THRESHOLD))
    
    def handle_back_readings(self, msg: LaserScan) -> None:
        self._back_distance = float('inf')
        back_readings = []

        for i, r in enumerate(msg.ranges):
            angle = self.normalize_angle(msg.angle_min + i * msg.angle_increment)

            if -math.pi/2 >= angle or angle >= math.pi/2:
                back_readings.append(r)

        if back_readings and self.isDiscontinuous(back_readings):
            self._back_distance = min(back_readings)
    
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
                current_time = self.get_clock().now().nanoseconds
                v, w = State.vw_correct_position(self.previous_time, current_time, self._wait_time)
                if w == 0.0:
                    self.state = State.WAIT_FOR_ROBOT
                    self._wait_time = Config.CORRECT_POSITION_ROTATION_TIME_AFTER_LOOSING_WALL

                return v, w

            case State.WAIT_FOR_ROBOT:
                current_time = self.get_clock().now().nanoseconds
                self._pd_controller.previous_time = current_time
                self.__pd_controller_velocity.previous_time = current_time
                return 0.0, 0.0

            case State.FOLLOW_WALL:    
                error = Config.DESIRED_WALL_DISTANCE - self._right_distance
                current_time = self.get_clock().now().nanoseconds
                P, D = self._pd_controller.computePD(error, current_time)
                omega = P + D
                #omega = self.clamp_value(omega, -Config.MAX_OMEGA, Config.MAX_OMEGA)
                #if abs(omega) < Config.OMEGA_ERROR:
                 #   omega = 0.0
                vel_error = Config.DESIRED_BACK_DISTANCE - self._back_distance
                Pv, Dv = self.__pd_controller_velocity.computePD(vel_error, current_time)
                v = Pv + Dv
                #amplitude = Config.HOST_VELOCITY - Config.VELOCITY_GAIN * abs(error)
                #v = amplitude
                return v, omega

            case _:
                #self.get_logger().error("Unknown state while computing velocities!")
                return 0.0, 0.0

    def update_state(self) -> None:        
        match self.state:
            case State.FIND_WALL:
                self.us_find_wall()

            case State.GO_TO_WALL:
                self.us_go_to_wall()


            case State.WAIT_FOR_ROBOT:
                if self._back_distance < Config.MAX_BACK_DISTANCE:
                    self.state = State.FOLLOW_WALL
                elif self._right_distance > 3 * Config.DESIRED_WALL_DISTANCE:
                    self.state = State.FIND_WALL
                    #self.get_logger().info("HOST | ROBOT DETECTED - Transition to FOLLOW_WALL")

            case State.FOLLOW_WALL:

                # Check for wall loss
                if self._right_distance > 3 * Config.DESIRED_WALL_DISTANCE:
                    self.state = State.FIND_WALL
                    #self.get_logger().info("HOST | Wall lost - Transition to FIND_WALL")

                # Check for robot lost behind
                elif math.isinf(self._back_distance) or self._back_distance > Config.MAX_BACK_DISTANCE:
                    self.state = State.WAIT_FOR_ROBOT
                    #self.get_logger().info("HOST | Transition to WAIT_FOR_ROBOT")
            

#Instead of running executable directly you can colcon build and run it from build folder
def main(args=None):
    rclpy.init(args=args)
    controller : HostController = HostController()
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
