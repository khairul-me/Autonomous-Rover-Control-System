#!/bin/bash
# Full Autonomous Rover System Launcher
# This script launches the complete autonomous rover simulation with navigation

set -e

echo "=========================================="
echo "  Autonomous Rover Full System Launcher"
echo "=========================================="
echo ""

# Source ROS 2 and workspace
source /opt/ros/humble/setup.bash
source /mnt/e/Rover/AutonomousRover/install/setup.bash

# Set display for Gazebo GUI (if using X server)
export DISPLAY=:0

echo "✅ ROS 2 and workspace sourced"
echo ""

# Launch full system (simulation + navigation + SLAM)
echo "🚀 Launching full autonomous rover system..."
echo "   - Gazebo simulation"
echo "   - Nav2 navigation stack"
echo "   - SLAM toolbox"
echo "   - Town world environment"
echo ""

ros2 launch autonomous_rover full_system.launch.py

