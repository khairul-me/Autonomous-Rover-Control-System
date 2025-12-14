# Autonomous Rover - Unified Project

**A complete autonomous rover simulation system with ROS 2 Humble and Gazebo 11**

---

## 🎯 Project Overview

This is a unified autonomous rover project featuring:
- **4-wheel differential drive** rover (Tesla-sized: 4.7m × 1.9m × 1.5m)
- **Complete sensor suite**: Velodyne VLP16 LiDAR, RealSense D455 camera (RGB+Depth), GPS, IMU
- **Computing boards**: Jetson, Raspberry Pi, Pixhawk 2.4.8 flight controller
- **Full autonomy**: Nav2 navigation, SLAM mapping, lane detection, obstacle avoidance
- **Realistic environment**: Town/street worlds for testing

---

## 📦 What's Included

### Sensors
- **LiDAR**: Velodyne VLP16 (3600 samples, 360°, 100m range, 20 Hz)
- **Camera**: RealSense D455 RGB (1280x800, 69° FOV, 30 Hz)
- **Depth Camera**: RealSense D455 Depth (1280x800, 0.1-10m range)
- **GPS**: GNSS with drift simulation
- **IMU**: 6-DOF, 200 Hz

### Autonomous Features
- ✅ **Lane Detection** - OpenCV-based lane following
- ✅ **Obstacle Avoidance** - LiDAR-based collision prevention
- ✅ **Pixhawk Bridge** - MAVLink/MAVROS integration
- ✅ **Nav2 Navigation** - Point A to B autonomous navigation
- ✅ **SLAM Mapping** - Real-time map building

---

## 🚀 Quick Start

### 1. Build the Workspace

```bash
cd /mnt/e/Rover/AutonomousRover
colcon build --symlink-install
source install/setup.bash
```

### 2. Launch Simulation Only

```bash
ros2 launch autonomous_rover simulation.launch.py
```

### 3. Launch Full Autonomous System (Simulation + Navigation)

```bash
ros2 launch autonomous_rover full_system.launch.py
```

---

## 📁 Project Structure

```
AutonomousRover/
├── src/
│   └── autonomous_rover/
│       ├── urdf/                    # Robot model
│       │   └── autonomous_rover.urdf.xacro
│       ├── worlds/                  # Gazebo environments
│       │   ├── autonomous_car_world.world
│       │   └── town_world.world
│       ├── launch/                  # Launch files
│       │   ├── simulation.launch.py
│       │   ├── navigation.launch.py
│       │   └── full_system.launch.py
│       ├── config/                  # Configuration
│       │   ├── nav2_params.yaml
│       │   └── slam_params.yaml
│       ├── scripts/                 # Autonomous features
│       │   ├── lane_detection.py
│       │   ├── obstacle_avoidance.py
│       │   └── pixhawk_bridge.py
│       ├── CMakeLists.txt
│       └── package.xml
└── README.md
```

---

## 🎮 Usage

### Basic Simulation

Launch Gazebo with the rover:

```bash
ros2 launch autonomous_rover simulation.launch.py
```

**Published Topics:**
- `/scan` - LiDAR data
- `/camera/image_raw` - RGB camera
- `/camera/depth/image_raw` - Depth camera
- `/gps/fix` - GPS position
- `/imu/data` - IMU data
- `/odom` - Odometry
- `/cmd_vel` - Velocity commands

### Autonomous Navigation

Launch full system with Nav2 and SLAM:

```bash
ros2 launch autonomous_rover full_system.launch.py
```

**Wait 30 seconds** for SLAM to initialize, then:

1. Open RViz2: `rviz2`
2. Add displays: RobotModel, Map, LaserScan, Camera
3. Use "2D Goal Pose" to set navigation goal
4. Watch the rover navigate autonomously!

### Manual Control

Control the rover manually:

```bash
ros2 topic pub /cmd_vel geometry_msgs/Twist "{linear: {x: 1.0}, angular: {z: 0.5}}"
```

Or use keyboard teleop:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

---

## 🧪 Testing

### Check if Simulation is Running

```bash
# List all topics
ros2 topic list

# Echo sensor data
ros2 topic echo /scan --once
ros2 topic echo /camera/image_raw --once
ros2 topic echo /odom --once
```

### View Camera Feed

```bash
ros2 run rqt_image_view rqt_image_view
```

Select topic: `/camera/image_raw`

### Check Navigation Status

```bash
# List all nodes
ros2 node list

# Check if Nav2 is running
ros2 node list | grep nav2

# Check if SLAM is running
ros2 node list | grep slam
```

---

## 🔧 Configuration

### Nav2 Parameters

Edit `config/nav2_params.yaml` to adjust:
- Robot radius: `robot_radius: 1.0`
- Max speed: `max_vel_x: 2.0`
- Safety distance: `inflation_radius: 1.5`

### SLAM Parameters

Edit `config/slam_params.yaml` to adjust:
- Map resolution: `resolution: 0.05`
- Max laser range: `max_laser_range: 20.0`
- Loop closing: `do_loop_closing: true`

---

## 🐛 Troubleshooting

### Gazebo Window Not Appearing (WSL2 Display Issue)

**Solution 1: Use WSLg (Windows 11)**
- WSLg should work automatically
- Check: `echo $WAYLAND_DISPLAY`

**Solution 2: Use VcXsrv (Windows 10/11)**
1. Download and install VcXsrv
2. Run XLaunch with "Disable access control" checked
3. In WSL: `export DISPLAY=$(cat /etc/resolv.conf | grep nameserver | awk '{print $2}'):0`

**Solution 3: Run Headless + RViz2**
```bash
ros2 launch autonomous_rover simulation.launch.py gui:=false
rviz2  # In another terminal
```

### Simulation Running But No Topics

```bash
# Source the workspace
source /opt/ros/humble/setup.bash
source install/setup.bash

# Check Gazebo is running
ps aux | grep gz
```

### Build Errors

```bash
# Clean build
rm -rf build install log
colcon build --symlink-install
```

---

## 📊 System Requirements

- **OS**: Ubuntu 22.04 (or WSL2 with Ubuntu 22.04)
- **ROS**: ROS 2 Humble
- **Gazebo**: Gazebo 11
- **RAM**: 8GB minimum, 16GB recommended
- **Disk**: 10GB free space

---

## 🎓 Next Steps

1. **Test autonomous navigation** - Set waypoints and watch the rover navigate
2. **Add obstacles** - Insert objects in Gazebo to test obstacle avoidance
3. **Tune parameters** - Adjust Nav2 and SLAM parameters for better performance
4. **Extend features** - Add more autonomous capabilities (traffic sign detection, etc.)

---

## 📝 License

MIT License

## 👤 Author

**Md Khairul Islam**  
Hobart and William Smith Colleges  
Email: khairul.islam@hws.edu

---

**Ready to run autonomous! 🚗💨**
