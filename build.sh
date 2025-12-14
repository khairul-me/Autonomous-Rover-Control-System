#!/bin/bash
# Build script for Autonomous Rover

echo "======================================"
echo "Building Autonomous Rover Workspace"
echo "======================================"

# Source ROS 2
echo "Sourcing ROS 2 Humble..."
source /opt/ros/humble/setup.bash

# Navigate to workspace
cd /mnt/e/Rover/AutonomousRover

# Build
echo "Building workspace..."
colcon build --symlink-install

# Check if build succeeded
if [ $? -eq 0 ]; then
    echo ""
    echo "======================================"
    echo "✅ BUILD SUCCESSFUL!"
    echo "======================================"
    echo ""
    echo "To use the workspace, run:"
    echo "  source /mnt/e/Rover/AutonomousRover/install/setup.bash"
    echo ""
    echo "To launch simulation:"
    echo "  ros2 launch autonomous_rover simulation.launch.py"
    echo ""
    echo "To launch full autonomous system:"
    echo "  ros2 launch autonomous_rover full_system.launch.py"
    echo ""
else
    echo ""
    echo "======================================"
    echo "❌ BUILD FAILED"
    echo "======================================"
    echo "Check the error messages above"
    exit 1
fi
