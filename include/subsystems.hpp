#pragma once

#include "EZ-Template/api.hpp"
#include "api.h"
#include "pros/adi.hpp"

extern Drive chassis;
// Ensures the file is only included once during compilation
#pragma once

// Includes the EZ-Template API for robot control
#include "EZ-Template/api.hpp"
// Includes the main PROS API header
#include "api.h"
// Includes PROS ADI (Analog/Digital Interface) header
#include "pros/adi.hpp"

// Declares the main drive chassis object (defined elsewhere)
extern Drive chassis;

// Defines the lift motor on port 11, reversed, with green gearset (200 RPM)
inline pros::Motor liftMotor(-11, pros::MotorGearset::green);
// Defines the hood motor on port 7, not reversed, with green gearset (200 RPM)
inline pros::Motor hoodMotor(7, pros::MotorGearset::green);
// Defines the intake motor on port 13, not reversed, with green gearset (200 RPM)
inline pros::Motor intakeMotor(13, pros::MotorGearset::green);
// Defines a digital output (solenoid) on ADI port 2 for the descore piston
inline pros::adi::DigitalOut descorePiston(2);
// Defines a digital output (solenoid) on ADI port 1 for the intake piston
inline pros::adi::DigitalOut intakePiston(1);
inline pros::adi::DigitalOut descoreExtender(3);