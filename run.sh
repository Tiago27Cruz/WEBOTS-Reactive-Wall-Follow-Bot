clear

echo "Stopping existing nodes and ROS daemon..."
pkill -f webots_ros2_driver
ros2 daemon stop

# Clear previous builds
echo "Cleaning previous builds..."
rm -rf build/ install/ log/

# Build the packages
echo "Building packages..."
colcon build --packages-select wall_follow_bot --symlink-install

# Source the workspace
echo "Sourcing workspace..."
source install/setup.bash

# Launch the application
echo "Launching wall follower..."
ros2 launch wall_follow_bot launch.py