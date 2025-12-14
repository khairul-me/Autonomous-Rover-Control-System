# 🚗 Starting the Autonomous Rover System

## Quick Start Command

```bash
wsl.exe -d Ubuntu-22.04 -u khairul -e bash -c "cd /mnt/e/Rover/AutonomousRover && source /opt/ros/humble/setup.bash && source install/setup.bash && export DISPLAY=:0 && ros2 launch autonomous_rover full_system.launch.py"
```

Or use the provided script:
```bash
wsl.exe -d Ubuntu-22.04 -u khairul -e bash /mnt/e/Rover/AutonomousRover/run_full_autonomous.sh
```

---

## What Gets Launched

### 1. **Gazebo Simulation**
- Town world environment with roads and buildings
- 4-wheel autonomous rover with full sensor suite
- Sensors:
  - ✅ Velodyne VLP16 LiDAR (360°, 100m range)
  - ✅ RealSense D455 RGB+Depth camera
  - ✅ GPS/GNSS sensor
  - ✅ IMU sensor
  - ✅ Odometry from differential drive

### 2. **Navigation Stack (Nav2)**
- Path planning and obstacle avoidance
- Controller for velocity commands
- Behavior trees for navigation tasks
- Costmaps for safe navigation

### 3. **SLAM (Simultaneous Localization and Mapping)**
- Real-time map building from LiDAR scans
- Localization within the map
- Loop closure detection

---

## Monitoring the System

### Check if Everything is Running

```bash
# List all topics (should see /scan, /camera/image_raw, /odom, /map, etc.)
ros2 topic list

# List all nodes (should see nav2, slam_toolbox, gazebo, etc.)
ros2 node list

# Check sensor data
ros2 topic echo /scan --once
ros2 topic echo /odom --once
```

### View the Camera Feed

```bash
ros2 run rqt_image_view rqt_image_view
```
Select topic: `/camera/image_raw`

### View LiDAR Scan

```bash
ros2 run rviz2 rviz2
```
Then add displays:
- RobotModel
- LaserScan (topic: `/scan`)
- Map (topic: `/map`)
- TF

---

## Controlling the Rover

### Manual Control (Keyboard Teleop)

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Use arrow keys to control the rover.

### Send Velocity Commands

```bash
# Move forward at 1 m/s
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 1.0, y: 0.0, z: 0.0}, angular: {z: 0.0}}"

# Turn left while moving
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5, y: 0.0, z: 0.0}, angular: {z: 0.5}}"
```

### Autonomous Navigation (Nav2)

**Wait 30-60 seconds** after launch for SLAM to initialize, then:

1. Open RViz2:
   ```bash
   ros2 run rviz2 rviz2
   ```

2. Configure RViz2:
   - Add `RobotModel` display
   - Add `Map` display (topic: `/map`)
   - Add `LaserScan` display (topic: `/scan`)
   - Add `TF` display
   - Add `2D Goal Pose` tool (top toolbar)

3. Set Navigation Goal:
   - Click "2D Goal Pose" button
   - Click on the map where you want the rover to go
   - Drag to set the orientation

4. Watch the rover navigate autonomously! 🎉

---

## Troubleshooting

### Gazebo Window Not Appearing

If you don't see the Gazebo 3D window:

1. **Check if X server is running** (for Windows):
   ```bash
   echo $DISPLAY
   ```

2. **Install VcXsrv** (Windows):
   - Download: https://sourceforge.net/projects/vcxsrv/
   - Run XLaunch with "Disable access control" checked
   - Keep it running

3. **Launch Gazebo client separately**:
   ```bash
   export DISPLAY=:0
   gzclient
   ```

### Navigation Not Working

1. **Wait for SLAM initialization** (30-60 seconds)
2. **Check if map is being published**:
   ```bash
   ros2 topic echo /map --once
   ```
3. **Verify Nav2 nodes are running**:
   ```bash
   ros2 node list | grep nav2
   ```

### Stop the Simulation

Press `Ctrl+C` in the terminal, or:
```bash
pkill -9 gzserver gzclient
pkill -9 ros2
```

---

## Expected Behavior

Once the system is running, you should observe:

1. ✅ **Gazebo window** showing the town world with the rover
2. ✅ **Sensors publishing data** (check `ros2 topic list`)
3. ✅ **SLAM building a map** (visible in RViz2 after ~30 seconds)
4. ✅ **Rover responds to manual commands** (`/cmd_vel`)
5. ✅ **Rover navigates autonomously** when given a goal pose in RViz2

---

## System Architecture

```
Gazebo Simulation
    ↓ (publishes sensor data)
ROS 2 Topics (/scan, /camera/image_raw, /odom, etc.)
    ↓
SLAM Toolbox (builds map)
    ↓ (publishes /map)
Nav2 Navigation Stack
    ↓ (reads /map, /scan, /odom)
    ↓ (publishes /cmd_vel)
Gazebo Differential Drive Plugin
    ↓ (moves the rover)
```

---

**Enjoy your autonomous rover! 🚗💨**

