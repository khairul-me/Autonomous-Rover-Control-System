# 🚗 Autonomous Rover - Quick Start Guide

## Step 01: Comprehensive Sensor Verification

### What This Does
Verifies all 8 sensors on your autonomous rover are working correctly:
- ✅ LiDAR (Velodyne VLP16) - 360° scanning
- ✅ RGB Camera (RealSense D455) - Visual perception
- ✅ Depth Camera - 3D obstacle detection
- ✅ IMU - Orientation & acceleration
- ✅ GPS - Global positioning
- ✅ Odometry - Position tracking
- ✅ Camera Info - Calibration data

---

## 🚀 Quick Start (One Command)

### Option 1: Launch Everything Together
```bash
cd /mnt/e/Rover/AutonomousRover
source install/setup.bash
ros2 launch autonomous_rover step01_verification.launch.py
```

This will:
1. Start Gazebo simulation with the rover
2. Automatically run sensor verification
3. Show real-time status updates every 2 seconds
4. Display final report after 15 seconds

---

## 📊 What You'll See

### Real-time Updates (every 2 seconds):
```
--- Status Update (2.0s elapsed) ---
  ✓ lidar           (42 msgs)
  ✓ camera_rgb      (60 msgs)
  ✓ camera_depth    (60 msgs)
  ✓ camera_info     (60 msgs)
  ✓ depth_info      (60 msgs)
  ✓ imu             (400 msgs)
  ✓ gps             (15 msgs)
  ✓ odom            (60 msgs)
```

### Final Report (after 15 seconds):
```
================================================================================
STEP 01: FINAL SENSOR VERIFICATION REPORT
================================================================================

SUMMARY: 8/8 sensors operational

✓ LIDAR: OPERATIONAL
  Topic: /scan
  Messages received: 300
  range_min: 0.1
  range_max: 100.0
  angle_min: -3.14159
  angle_max: 3.14159
  num_readings: 3600

✓ CAMERA_RGB: OPERATIONAL
  Topic: /camera/image_raw
  Messages received: 450
  width: 1280
  height: 800
  encoding: rgb8

✓ CAMERA_DEPTH: OPERATIONAL
  Topic: /camera/depth/image_raw
  Messages received: 450
  width: 1280
  height: 800
  encoding: 32FC1

✓ IMU: OPERATIONAL
  Topic: /imu/data
  Messages received: 3000
  orientation: x=0.000, y=0.000, z=0.000, w=1.000
  angular_velocity: x=0.000, y=0.000, z=0.000
  linear_acceleration: x=0.000, y=0.000, z=9.810

✓ GPS: OPERATIONAL
  Topic: /gps/fix
  Messages received: 75
  latitude: 0.0
  longitude: 0.0
  altitude: 0.0

✓ ODOM: OPERATIONAL
  Topic: /odom
  Messages received: 450
  position: x=0.000, y=0.000, z=0.000
  linear_vel: x=0.000, y=0.000
  angular_vel: z=0.000

================================================================================
RESULT: ✓ ALL SENSORS VERIFIED SUCCESSFULLY!
The autonomous rover is ready for navigation and autonomy tasks.
================================================================================
```

---

## 🔧 Alternative: Manual Testing

If you want more control, run in separate terminals:

### Terminal 1: Start Simulation
```bash
cd /mnt/e/Rover/AutonomousRover
source install/setup.bash
ros2 launch autonomous_rover simulation.launch.py
```

### Terminal 2: Run Verification
```bash
cd /mnt/e/Rover/AutonomousRover
source install/setup.bash
ros2 run autonomous_rover step01_sensor_verification.py
```

---

## 🎯 Success Criteria

| Status | Sensors Working | Action |
|--------|----------------|---------|
| ✅ **PASS** | 8/8 | Proceed to Step 02 |
| ⚠️ **PARTIAL** | 6-7/8 | Check warnings, may proceed |
| ❌ **FAIL** | <6/8 | Troubleshoot before continuing |

---

## 🐛 Troubleshooting

### Problem: No sensors receiving data

**Solution 1**: Check if Gazebo is running
```bash
ros2 topic list
```
You should see topics like `/scan`, `/camera/image_raw`, `/imu/data`, etc.

**Solution 2**: Check for Gazebo errors
Look at the Gazebo terminal window for red error messages about plugin loading.

**Solution 3**: Verify simulation is running
In Gazebo, click the ▶️ play button at the bottom to start the simulation.

### Problem: Some sensors missing

**Check specific sensor**:
```bash
# Check if topic exists
ros2 topic list | grep scan

# Try to read one message
ros2 topic echo /scan --once

# Check publishing rate
ros2 topic hz /scan
```

### Problem: Build errors

**Rebuild from scratch**:
```bash
cd /mnt/e/Rover/AutonomousRover
rm -rf build install log
./build.sh
```

---

## 📈 Visualize Sensors in RViz2

Want to see the sensor data visually?

```bash
# Terminal 3 (while simulation is running)
ros2 run rviz2 rviz2
```

Then add these displays:
1. **RobotModel** - See the rover
2. **LaserScan** - Topic: `/scan` - See LiDAR rays
3. **Image** - Topic: `/camera/image_raw` - See camera view
4. **TF** - See coordinate frames
5. **Odometry** - Topic: `/odom` - See position

---

## 📝 Useful Commands

### List all topics:
```bash
ros2 topic list
```

### Check topic frequency:
```bash
ros2 topic hz /scan
ros2 topic hz /camera/image_raw
ros2 topic hz /imu/data
```

### View TF tree:
```bash
ros2 run tf2_tools view_frames
# Opens frames.pdf showing all coordinate transformations
```

### Monitor specific sensor:
```bash
ros2 topic echo /scan
ros2 topic echo /imu/data
ros2 topic echo /odom
```

---

## ✅ Next Steps

Once Step 01 passes:

1. **Step 02**: Motor Control & Movement Testing
2. **Step 03**: SLAM & Mapping Verification
3. **Step 04**: Autonomous Navigation Testing
4. **Step 05**: Lane Detection Integration
5. **Step 06**: Obstacle Avoidance Testing

---

## 💡 Tips

- The verification runs automatically for 15 seconds
- You can press `Ctrl+C` to exit early
- All sensor specs are documented in `STEP01_VERIFICATION.md`
- The rover should be visible in Gazebo with blue body and gray wheels
- LiDAR rays should be visible (blue lines) if visualization is enabled

---

## 📚 Documentation

- Full details: `STEP01_VERIFICATION.md`
- Rover specs: `README.md`
- URDF file: `src/autonomous_rover/urdf/autonomous_rover.urdf.xacro`

---

**Ready to start?** Run the command at the top and watch your sensors come to life! 🎉
