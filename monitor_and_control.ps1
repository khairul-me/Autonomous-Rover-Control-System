# PowerShell Script to Monitor and Control Autonomous Rover
# Run this after launching the simulation

Write-Host "`n========================================" -ForegroundColor Cyan
Write-Host "  Autonomous Rover Monitor & Control" -ForegroundColor Cyan
Write-Host "========================================`n" -ForegroundColor Cyan

# Function to check system status
function Check-SystemStatus {
    Write-Host "Checking system status...`n" -ForegroundColor Yellow
    
    wsl.exe -d Ubuntu-22.04 -u khairul -e bash -c "source /opt/ros/humble/setup.bash && source /mnt/e/Rover/AutonomousRover/install/setup.bash && echo '=== Active Topics ===' && ros2 topic list | head -15 && echo -e '\n=== Active Nodes ===' && ros2 node list | head -20"
}

# Function to view camera feed
function View-CameraFeed {
    Write-Host "`nOpening camera feed viewer...`n" -ForegroundColor Green
    wsl.exe -d Ubuntu-22.04 -u khairul -e bash -c "source /opt/ros/humble/setup.bash && source /mnt/e/Rover/AutonomousRover/install/setup.bash && export DISPLAY=:0 && ros2 run rqt_image_view rqt_image_view"
}

# Function to open RViz2 for visualization
function Open-RViz2 {
    Write-Host "`nOpening RViz2 for visualization...`n" -ForegroundColor Green
    Write-Host "In RViz2, add these displays:" -ForegroundColor Yellow
    Write-Host "  - RobotModel" -ForegroundColor White
    Write-Host "  - Map (topic: /map)" -ForegroundColor White
    Write-Host "  - LaserScan (topic: /scan)" -ForegroundColor White
    Write-Host "  - TF" -ForegroundColor White
    Write-Host "  - 2D Goal Pose (toolbar button)`n" -ForegroundColor White
    
    wsl.exe -d Ubuntu-22.04 -u khairul -e bash -c "source /opt/ros/humble/setup.bash && source /mnt/e/Rover/AutonomousRover/install/setup.bash && export DISPLAY=:0 && ros2 run rviz2 rviz2"
}

# Function to send velocity command
function Move-Rover {
    param(
        [double]$LinearX = 0.0,
        [double]$AngularZ = 0.0
    )
    
    Write-Host "`nSending velocity command: linear_x=$LinearX, angular_z=$AngularZ`n" -ForegroundColor Green
    wsl.exe -d Ubuntu-22.04 -u khairul -e bash -c "source /opt/ros/humble/setup.bash && source /mnt/e/Rover/AutonomousRover/install/setup.bash && ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{linear: {x: $LinearX, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: $AngularZ}}'"
}

# Function to start keyboard teleop
function Start-KeyboardControl {
    Write-Host "`nStarting keyboard teleop...`n" -ForegroundColor Green
    Write-Host "Use arrow keys to control the rover:" -ForegroundColor Yellow
    Write-Host "  ↑ - Move forward" -ForegroundColor White
    Write-Host "  ↓ - Move backward" -ForegroundColor White
    Write-Host "  ← - Turn left" -ForegroundColor White
    Write-Host "  → - Turn right" -ForegroundColor White
    Write-Host "  Space - Stop" -ForegroundColor White
    Write-Host "  q - Quit`n" -ForegroundColor White
    
    wsl.exe -d Ubuntu-22.04 -u khairul -e bash -c "source /opt/ros/humble/setup.bash && source /mnt/e/Rover/AutonomousRover/install/setup.bash && ros2 run teleop_twist_keyboard teleop_twist_keyboard"
}

# Function to open Gazebo client (if window not visible)
function Open-GazeboWindow {
    Write-Host "`nOpening Gazebo client window...`n" -ForegroundColor Green
    wsl.exe -d Ubuntu-22.04 -u khairul -e bash -c "export DISPLAY=:0 && gzclient"
}

# Main menu
function Show-Menu {
    Write-Host "`nSelect an option:" -ForegroundColor Cyan
    Write-Host "  1. Check system status" -ForegroundColor White
    Write-Host "  2. View camera feed" -ForegroundColor White
    Write-Host "  3. Open RViz2 (for visualization and navigation)" -ForegroundColor White
    Write-Host "  4. Start keyboard control" -ForegroundColor White
    Write-Host "  5. Move forward (1 m/s)" -ForegroundColor White
    Write-Host "  6. Turn left while moving" -ForegroundColor White
    Write-Host "  7. Stop rover" -ForegroundColor White
    Write-Host "  8. Open Gazebo window" -ForegroundColor White
    Write-Host "  9. Exit`n" -ForegroundColor White
}

# Interactive menu
while ($true) {
    Show-Menu
    $choice = Read-Host "Enter your choice (1-9)"
    
    switch ($choice) {
        "1" { Check-SystemStatus }
        "2" { View-CameraFeed }
        "3" { Open-RViz2 }
        "4" { Start-KeyboardControl }
        "5" { Move-Rover -LinearX 1.0 -AngularZ 0.0 }
        "6" { Move-Rover -LinearX 0.5 -AngularZ 0.5 }
        "7" { Move-Rover -LinearX 0.0 -AngularZ 0.0 }
        "8" { Open-GazeboWindow }
        "9" { 
            Write-Host "`nExiting...`n" -ForegroundColor Yellow
            break 
        }
        default { 
            Write-Host "`nInvalid choice. Please try again.`n" -ForegroundColor Red 
        }
    }
}

