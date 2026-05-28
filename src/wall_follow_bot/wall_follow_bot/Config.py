class Config:
    # RAGEBAITS
    GO_BACK = False

    # Distances
    MAX_DISTANCE = 0.1
    MIN_WALL_DETECTION_DIST: float = 8.5
    DESIRED_WALL_DISTANCE: float = 0.4
    DESIRED_BACK_DISTANCE: float = 0.6
    MAX_BACK_DISTANCE = DESIRED_WALL_DISTANCE - 0.1

    # Wall following PID controller parameters
    PROPORTIONAL_GAIN: float = 1.5  # Kp
    DERIVATIVE_GAIN: float = 3.0  # Kd
    VELOCITY_GAIN: float = 0.3  # Kv
    DEFAULT_VELOCITY: float = 0.15
    INTEGRAL_GAIN: float = 0.001  # Ki
    OMEGA_ERROR: float = 0.02
    HOST_VELOCITY: float = 0.2
    SINUSOIDAL_FREQUENCY: float = 0.5

    # Host Waiting PID controller parameters
    PROPORTIONAL_GAIN_WAIT: float = 0.3  # Kp
    DERIVATIVE_GAIN_WAIT: float = 0.6  # Kd
    INTEGRAL_GAIN_WAIT: float = 0.001  # Ki

    # MAXIMUMS
    MAX_VELOCITY: float = 6.66
    MAX_OMEGA: float = 2.0
    MAX_INTEGRAL: float = 0.5

    # ROS2 parameters
    TIMER_PERIOD: float = 0.025
    QUEUE_SIZE: int = 10

    # Obstacles
    FRONT_OBSTACLE_THRESHOLD: float = 0.8
    OBSTACLE_AVOID_LINEAR_VEL: float = -0.2
    OBSTACLE_AVOID_ANGULAR_VEL: float = 0.8
    HOST_VELOCITY_GAIN: float = 0.3

    # State machine
    FIND_WALL_LINEAR_VEL: float = 0.0
    FIND_WALL_ANGULAR_VEL: float = 0.3

    APPROACH_SPEED_FACTOR: float = 0.3
    APPROACH_ANGLE_FACTOR: float = 1.5

    CORRECT_POSITION_ROTATION_TIME: float = 4.5
    CORRECT_POSITION_ROTATION_TIME_AFTER_LOOSING_WALL: float = 1.5
    CORRECT_POSITION_ROTATION_SPEED: float = 0.4

    # TurtleBot Params
    WHEEL_SEPERATION: float = 0.16
    WHEEL_SEPERATION_MULTIPLIER: float = 1.112
    WHEEL_RADIUS: float = 0.033

    # Lidar Params
    BACK_DISCONTINUITY_THRESHOLD: float = 0.22

    # Trajectory Plot
    MAX_PLOT_POINTS: int = 150
