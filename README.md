# Rogue Robotics - VEX Robotics Team Code

A comprehensive VEX Robotics competition codebase featuring advanced autonomous routines, subsystem control, and precision drive mechanics using the EZ-Template library.

## 🤖 Overview

This is a fully functional VEX Robotics V5 competition code built with:
- **Framework**: PROS (Purdue Robotics Operating System)
- **Drive Template**: EZ-Template v3.2.2
- **Language**: C++
- **Robot Type**: Pushback-style robot with lift, hood, and intake mechanisms

## 📋 Project Structure

```
├── src/
│   ├── main.cpp          # Main program entry point with initialization
│   └── autons.cpp        # Autonomous routines and PID constants
├── include/
│   ├── main.h            # Main header file
│   ├── subsystems.hpp    # Motor and pneumatic subsystem definitions
│   ├── autons.hpp        # Autonomous routine declarations
│   ├── EZ-Template/      # EZ-Template library headers
│   ├── liblvgl/          # LVGL graphics library
│   ├── okapi/            # OKapi motor library
│   └── pros/             # PROS API headers
├── firmware/             # Firmware files and linker scripts
├── bin/                  # Compiled binaries
├── Makefile              # Build configuration
└── project.pros          # PROS project metadata
```

## 🎛️ Subsystems

### Drive Chassis
- **Left Motors**: Ports 4, -6, -5 (reversed)
- **Right Motors**: Ports -1, 2, 3 (reversed)
- **IMU**: Port 10
- **Wheel Diameter**: 3.25 inches
- **Max RPM**: 450

#### Tracking Wheels (Odometry)
- **Horizontal Tracker**: Port -8 (2" diameter, 4.5" offset)
- **Vertical Tracker**: Port 9 (2" diameter, 1.5" offset)

### Lifting Mechanism
- **Motor**: Port 11 (green gearset, reversed)
- **Purpose**: Lift mechanism for high goal scoring

### Hood Mechanism
- **Motor**: Port 7 (green gearset)
- **Purpose**: Goal hood control

### Intake System
- **Motor**: Port 13 (green gearset)
- **Intake Piston**: ADI Port 1
- **Purpose**: Ball intake

### Pneumatic Controls
- **Descore Piston**: ADI Port 2
- **Descore Extender**: ADI Port 3

### Sensors
- **Optical Sensor**: Port 15 (for color detection)

## ⚙️ PID Constants

The robot uses sophisticated PID control for precision movement:

```cpp
// Drive Constants
chassis.pid_drive_constants_set(10.0, 0.0, 75.0);

// Heading Constants
chassis.pid_heading_constants_set(11.5, 0.0, 20.0);

// Turn Constants
chassis.pid_turn_constants_set(3.3, 0.03, 20.0, 18.0);

// Swing Constants
chassis.pid_swing_constants_set(6.0, 0.0, 65.0);

// Odometry Constants
chassis.pid_odom_angular_constants_set(6.5, 0.0, 52.5);
chassis.pid_odom_boomerang_constants_set(5.8, 0.0, 32.5);
```

## 🎯 Autonomous Routines

The robot includes three selectable autonomous routines:

1. **Red Right Using Odom** - 7 ball high goal
   - Optimized for right-side starting position
   - Uses odometry for precise positioning
   
2. **Skills Auton** - Full skills run
   - Designed for maximum points in skills challenge
   
3. **Red Left Using Odom** - 7 ball high goal
   - Optimized for left-side starting position
   - Uses odometry for precise positioning

### Drive Constants
- **Drive Speed**: 110/127
- **Turn Speed**: 90/127
- **Swing Speed**: 110/127

## 🏗️ Building and Deploying

### Prerequisites
- PROS CLI installed
- VEX V5 Brain connected via USB
- C++ compiler compatible with PROS

### Build
```bash
make clean
make
```

### Upload to Robot
```bash
make upload
```

### Monitor/Debug
```bash
pros terminal
```

## 🎮 Controls

### Autonomous Mode
- Autonomous mode is selected using the LLEMU (LVGL Emulator) selector before the match
- Three routines are available for selection

### Operator Control
- **Drive**: Left joystick (forward/backward) + Right joystick (left/right)
- **Curve Adjustment**: Buttons on joysticks (modifiable via controller buttons)
- **Lift**: To be mapped to controller axes
- **Intake**: To be mapped to controller buttons
- **Pneumatics**: To be mapped to controller buttons

## 📊 Features

### Advanced Motion Control
- ✅ Odometry-based positioning with tracking wheels
- ✅ PID-controlled drive, turn, and swing movements
- ✅ Boomerang motion for curved paths
- ✅ Slew rate limiting for smooth acceleration

### Chassis Configuration
- ✅ 6-motor drivetrain (3 per side)
- ✅ Dual tracking wheel odometry system
- ✅ IMU-based heading control
- ✅ Active brake with adjustable kP

### User Interface
- ✅ LLEMU autonomous selector
- ✅ Curve adjustment with controller buttons
- ✅ Status feedback via controller rumble (calibration indicator)

## 📝 Configuration Notes

### Tracking Wheel Setup
- Ensure horizontal tracker is positioned in front of the robot's midline
- Vertical tracker should be left of the robot's centerline
- Adjust offsets in `main.cpp` if tracking wheel positions change

### Motor Reversals
- Port 4: Normal
- Port -6: Reversed
- Port -5: Reversed
- Port -1: Reversed
- Port 2: Normal
- Port 3: Normal

## 🔧 Customization

### Adjusting Speed Constants
Modify in `autons.cpp`:
```cpp
const int DRIVE_SPEED = 110;    // Adjust drive max speed
const int TURN_SPEED = 90;      // Adjust turn max speed
const int SWING_SPEED = 110;    // Adjust swing max speed
```

### Tuning PID Values
Modify in `default_constants()` function in `autons.cpp`. Start with small adjustments:
- **Increase P**: Faster response (but may overshoot)
- **Increase I**: Helps reach target when P isn't enough
- **Increase D**: Reduces overshoot and oscillation

## 📚 Libraries

- **EZ-Template v3.2.2**: Simplified drive and autonomous control
- **PROS v4.1.1+**: Core robotics OS
- **LVGL**: Graphics library for display
- **OKapi**: Motor control library

## 🐛 Troubleshooting

### Robot Drifts to One Side
- Check motor polarity (verify + and - connections)
- Recalibrate IMU
- Verify tracking wheel calibration

### Autonomous Routine Doesn't Complete
- Check battery voltage
- Verify motor gearsets are correct
- Tune PID constants gradually

### Odometry Tracking is Inaccurate
- Ensure tracking wheels rotate freely
- Verify wheel diameter measurements
- Check offsets from robot center

## 📄 License

This project uses:
- PROS: MPL 2.0 License
- EZ-Template: Purdue ACM SIGBots
- LVGL: Custom license (permissive)

## 🤝 Contributing

For modifications and improvements, ensure:
1. Test all autonomous routines
2. Verify PID constants for your specific robot
3. Document any subsystem changes
4. Test operator control thoroughly before competition

## 📞 Support

For issues with:
- **PROS**: https://pros.cs.purdue.edu/
- **EZ-Template**: https://ez-robotics.github.io/EZ-Template/
- **VEX Documentation**: https://www.vexrobotics.com/

---

**Last Updated**: April 2026  
**Robot Type**: VEX Robotics Competition (Pushback)  
**Status**: ✅ Fully Functional