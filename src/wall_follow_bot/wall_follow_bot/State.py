from enum import Enum
from .Config import Config

class State(Enum):
    FIND_WALL = 0
    GO_TO_WALL = 1
    CORRECT_POSITION = 2
    FOLLOW_WALL = 3
    WAIT_FOR_ROBOT = 4

    # Velocity computation methods

    def vw_find_wall(front_distance: float) -> tuple[float, float]:
        
        return Config.FIND_WALL_LINEAR_VEL, Config.FIND_WALL_ANGULAR_VEL
    
    def vw_go_to_wall(front_distance: float, closest_distance: float, closest_angle: float) -> tuple[float, float]:
        #if front_distance < Config.DESIRED_WALL_DISTANCE - 0.2:
         #   return -0.1, 0.3
        if front_distance <= Config.DESIRED_WALL_DISTANCE:
            return 0.0, 0.0

        approach_speed = min(Config.APPROACH_SPEED_FACTOR, closest_distance * Config.APPROACH_SPEED_FACTOR)
        angular_velocity = Config.APPROACH_ANGLE_FACTOR * closest_angle
        return approach_speed, angular_velocity
    
    def vw_correct_position(previous_time: float, current_time: float, wait_time: float):
        if (current_time - previous_time)/1e9 >= wait_time:
            return 0.0, 0.0
        return 0.0, Config.CORRECT_POSITION_ROTATION_SPEED