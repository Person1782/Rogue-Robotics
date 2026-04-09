#include "main.h"
#include "subsystems.hpp"

/////
// For installation, upgrading, documentations, and tutorials, check out our website!
// https://ez-robotics.github.io/EZ-Template/
/////

// These are out of 127
const int DRIVE_SPEED = 110;
const int TURN_SPEED = 90;
const int SWING_SPEED = 110;

///
// Constants
///
void default_constants() {
  // P, I, D, and Start I
  chassis.pid_drive_constants_set(10.0, 0.0, 75.0);         // Fwd/rev constants, used for odom and non odom motions
  chassis.pid_heading_constants_set(11.5, 0.0, 20.0);        // Holds the robot straight while going forward without odom
  chassis.pid_turn_constants_set(3.3, 0.03, 20.0, 18.0);     // Turn in place constants
  chassis.pid_swing_constants_set(6.0, 0.0, 65.0);           // Swing constants
  chassis.pid_odom_angular_constants_set(6.5, 0.0, 52.5);    // Angular control for odom motions
  chassis.pid_odom_boomerang_constants_set(5.8, 0.0, 32.5);  // Angular control for boomerang motions

  // Exit conditions
  chassis.pid_turn_exit_condition_set(90, 3_deg, 250, 7_deg, 500, 500);
  chassis.pid_swing_exit_condition_set(90, 3_deg, 250, 7_deg, 500, 500);
  chassis.pid_drive_exit_condition_set(90, 1_in, 250, 3_in, 500, 500);
  chassis.pid_odom_turn_exit_condition_set(90, 3_deg, 250, 7_deg, 500, 750);
  chassis.pid_odom_drive_exit_condition_set(90, 1_in, 250, 3_in, 500, 750);
  chassis.pid_turn_chain_constant_set(3_deg);
  chassis.pid_swing_chain_constant_set(5_deg);
  chassis.pid_drive_chain_constant_set(3_in);

  // Slew constants
  chassis.slew_turn_constants_set(3_deg, 70);
  chassis.slew_drive_constants_set(3_in, 70);
  chassis.slew_swing_constants_set(3_in, 80);

  // The amount that turns are prioritized over driving in odom motions
  // - if you have tracking wheels, you can run this higher.  1.0 is the max
  chassis.odom_turn_bias_set(0.9);

  chassis.odom_look_ahead_set(7_in);           // This is how far ahead in the path the robot looks at
  chassis.odom_boomerang_distance_set(16_in);  // This sets the maximum distance away from target that the carrot point can be
  chassis.odom_boomerang_dlead_set(0.625);     // This handles how aggressive the end of boomerang motions are

  chassis.pid_angle_behavior_set(ez::shortest);  // Changes the default behavior for turning, this defaults it to the shortest path there
}

///
// Drive Example
///
void drive_example() {
  // The first parameter is target inches
  // The second parameter is max speed the robot will drive at
  // The third parameter is a boolean (true or false) for enabling/disabling a slew at the start of drive motions
  // for slew, only enable it when the drive distance is greater than the slew distance + a few inches

  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_drive_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();
}

///
// Turn Example
///
void turn_example() {
  // The first parameter is the target in degrees
  // The second parameter is max speed the robot will drive at

  chassis.pid_turn_set(90_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();
}

///
// Combining Turn + Drive
///
void drive_and_turn() {
  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(-45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(-24_in, DRIVE_SPEED, true);
  chassis.pid_wait();
}

///
// Wait Until and Changing Max Speed
///
void wait_until_change_speed() {
  // pid_wait_until will wait until the robot gets to a desired position

  // When the robot gets to 6 inches slowly, the robot will travel the remaining distance at full speed
  chassis.pid_drive_set(24_in, 30, true);
  chassis.pid_wait_until(6_in);
  chassis.pid_speed_max_set(DRIVE_SPEED);  // After driving 6 inches at 30 speed, the robot will go the remaining distance at DRIVE_SPEED
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(-45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  // When the robot gets to -6 inches slowly, the robot will travel the remaining distance at full speed
  chassis.pid_drive_set(-24_in, 30, true);
  chassis.pid_wait_until(-6_in);
  chassis.pid_speed_max_set(DRIVE_SPEED);  // After driving 6 inches at 30 speed, the robot will go the remaining distance at DRIVE_SPEED
  chassis.pid_wait();
}

///
// Swing Example
///
void swing_example() {
  // The first parameter is ez::LEFT_SWING or ez::RIGHT_SWING
  // The second parameter is the target in degrees
  // The third parameter is the speed of the moving side of the drive
  // The fourth parameter is the speed of the still side of the drive, this allows for wider arcs

  chassis.pid_swing_set(ez::LEFT_SWING, 45_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::RIGHT_SWING, 0_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::RIGHT_SWING, 45_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::LEFT_SWING, 0_deg, SWING_SPEED, 45);
  chassis.pid_wait();
}

///
// Motion Chaining
///
void motion_chaining() {
  // Motion chaining is where motions all try to blend together instead of individual movements.
  // This works by exiting while the robot is still moving a little bit.
  // To use this, replace pid_wait with pid_wait_quick_chain.
  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(-45_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  // Your final motion should still be a normal pid_wait
  chassis.pid_drive_set(-24_in, DRIVE_SPEED, true);
  chassis.pid_wait();
}

///
// Auto that tests everything
///
void combining_movements() {
  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::RIGHT_SWING, -45_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(-24_in, DRIVE_SPEED, true);
  chassis.pid_wait();
}

///
// Interference example
///
void tug(int attempts) {
  for (int i = 0; i < attempts - 1; i++) {
    // Attempt to drive backward
    printf("i - %i", i);
    chassis.pid_drive_set(-12_in, 127);
    chassis.pid_wait();

    // If failsafed...
    if (chassis.interfered) {
      chassis.drive_sensor_reset();
      chassis.pid_drive_set(-2_in, 20);
      pros::delay(1000);
    }
    // If the robot successfully drove back, return
    else {
      return;
    }
  }
}

// If there is no interference, the robot will drive forward and turn 90 degrees.
// If interfered, the robot will drive forward and then attempt to drive backward.
void interfered_example() {
  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  if (chassis.interfered) {
    tug(3);
    return;
  }

  chassis.pid_turn_set(90_deg, TURN_SPEED);
  chassis.pid_wait();
}

///
// Odom Drive PID
///
void odom_drive_example() {
  // This works the same as pid_drive_set, but it uses odom instead!
  // You can replace pid_drive_set with pid_odom_set and your robot will
  // have better error correction.

  chassis.pid_odom_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_odom_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();

  chassis.pid_odom_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();
}

///
// Odom Pure Pursuit
///
void odom_pure_pursuit_example() {
  // Drive to 0, 30 and pass through 6, 10 and 0, 20 on the way, with slew
  chassis.pid_odom_set({{{6_in, 10_in}, fwd, DRIVE_SPEED},
                        {{0_in, 20_in}, fwd, DRIVE_SPEED},
                        {{0_in, 30_in}, fwd, DRIVE_SPEED}},
                       true);
  chassis.pid_wait();

  // Drive to 0, 0 backwards
  chassis.pid_odom_set({{0_in, 0_in}, rev, DRIVE_SPEED},
                       true);
  chassis.pid_wait();
}

///
// Odom Pure Pursuit Wait Until
///
void odom_pure_pursuit_wait_until_example() {
  chassis.pid_odom_set({{{0_in, 24_in}, fwd, DRIVE_SPEED},
                        {{12_in, 24_in}, fwd, DRIVE_SPEED},
                        {{24_in, 24_in}, fwd, DRIVE_SPEED}},
                       true);
  chassis.pid_wait_until_index(1);  // Waits until the robot passes 12, 24
  // Intake.move(127);  // Set your intake to start moving once it passes through the second point in the index
  chassis.pid_wait();
  // Intake.move(0);  // Turn the intake off
}

///
// Odom Boomerang
///
void odom_boomerang_example() {
  chassis.pid_odom_set({{0_in, 24_in, 45_deg}, fwd, DRIVE_SPEED},
                       true);
  chassis.pid_wait();

  chassis.pid_odom_set({{0_in, 0_in, 0_deg}, rev, DRIVE_SPEED},
                       true);
  chassis.pid_wait();
}

///
// Odom Boomerang Injected Pure Pursuit
///
void odom_boomerang_injected_pure_pursuit_example() {
  chassis.pid_odom_set({{{0_in, 24_in, 45_deg}, fwd, DRIVE_SPEED},
                        {{12_in, 24_in}, fwd, DRIVE_SPEED},
                        {{24_in, 24_in}, fwd, DRIVE_SPEED}},
                       true);
  chassis.pid_wait();

  chassis.pid_odom_set({{0_in, 0_in, 0_deg}, rev, DRIVE_SPEED},
                       true);
  chassis.pid_wait();
}

///
// Calculate the offsets of your tracking wheels
///
void measure_offsets() {
  // Number of times to test
  int iterations = 10;

  // Our final offsets
  double l_offset = 0.0, r_offset = 0.0, b_offset = 0.0, f_offset = 0.0;

  // Reset all trackers if they exist
  if (chassis.odom_tracker_left != nullptr) chassis.odom_tracker_left->reset();
  if (chassis.odom_tracker_right != nullptr) chassis.odom_tracker_right->reset();
  if (chassis.odom_tracker_back != nullptr) chassis.odom_tracker_back->reset();
  if (chassis.odom_tracker_front != nullptr) chassis.odom_tracker_front->reset();
  
  for (int i = 0; i < iterations; i++) {
    // Reset pid targets and get ready for running an auton
    chassis.pid_targets_reset();
    chassis.drive_imu_reset();
    chassis.drive_sensor_reset();
    chassis.drive_brake_set(MOTOR_BRAKE_HOLD);
    chassis.odom_xyt_set(0_in, 0_in, 0_deg);
    double imu_start = chassis.odom_theta_get();
    double target = i % 2 == 0 ? 90 : 270;  // Switch the turn target every run from 270 to 90

    // Turn to target at half power
    chassis.pid_turn_set(target, 63, ez::raw);
    chassis.pid_wait();
    pros::delay(250);

    // Calculate delta in angle
    double t_delta = util::to_rad(fabs(util::wrap_angle(chassis.odom_theta_get() - imu_start)));

    // Calculate delta in sensor values that exist
    double l_delta = chassis.odom_tracker_left != nullptr ? chassis.odom_tracker_left->get() : 0.0;
    double r_delta = chassis.odom_tracker_right != nullptr ? chassis.odom_tracker_right->get() : 0.0;
    double b_delta = chassis.odom_tracker_back != nullptr ? chassis.odom_tracker_back->get() : 0.0;
    double f_delta = chassis.odom_tracker_front != nullptr ? chassis.odom_tracker_front->get() : 0.0;

    // Calculate the radius that the robot traveled
    l_offset += l_delta / t_delta;
    r_offset += r_delta / t_delta;
    b_offset += b_delta / t_delta;
    f_offset += f_delta / t_delta;
  }

  // Average all offsets
  l_offset /= iterations;
  r_offset /= iterations;
  b_offset /= iterations;
  f_offset /= iterations;

  // Set new offsets to trackers that exist
  if (chassis.odom_tracker_left != nullptr) chassis.odom_tracker_left->distance_to_center_set(l_offset);
  if (chassis.odom_tracker_right != nullptr) chassis.odom_tracker_right->distance_to_center_set(r_offset);
  if (chassis.odom_tracker_back != nullptr) chassis.odom_tracker_back->distance_to_center_set(b_offset);
  if (chassis.odom_tracker_front != nullptr) chassis.odom_tracker_front->distance_to_center_set(f_offset);
}

// . . .
// Make your own autonomous functions here!
// . . .

// Autonomous routine for scoring high goals from the right side

void rightSideHighGoal() {
  chassis.odom_xyt_set(-61_in, -16.5_in, 90_deg);
  //start to the right of the parking zone paralell to it and touching wall
  intakePiston.set_value(false);
  //retract piston
  chassis.pid_drive_set(14_in, 127, false, 90);
  chassis.pid_wait();
  //drive forward 14 inches at full speed, then wait until the robot is done with the task
  chassis.pid_drive_set(18_in, 127, false, 90);
  chassis.pid_wait();
  //drive forward 12 inches at 45 speed (keep going forward but slow down), then wait until the robot is done with the task
  chassis.pid_turn_set(125_deg, 127, false);
  chassis.pid_wait();
  //turn left to 125 degrees at full speed, then wait until the robot is done with the task
  liftMotor.move(127);
  intakeMotor.move(127);
  //start the intake motors to intake the balls we are about to go pick up
  chassis.pid_drive_set(20_in, 90, false, 135);
  chassis.pid_wait();
  //drive forward 22 inches at 40 speed, then wait until the robot is done with the task, end at robot facing 135 degrees
  chassis.pid_drive_set(-20_in, 127, false, 135);
  chassis.pid_wait();
  //drive backward 22 inches at full speed, then wait until the robot is done with the task, end at robot facing 135 degrees
  chassis.pid_turn_set(90_deg, 127, false);
  chassis.pid_wait();
  //turn left to 90 degrees at 90 speed, then wait until the robot is done with the task
  chassis.pid_drive_set(-10_in, 127, false, 90);
  chassis.pid_wait();
  //drive backward 10 inches at 100 speed, then wait until the robot is done with the task, end at robot facing 90 degrees
  chassis.pid_turn_set(180_deg, 127, false);
  chassis.pid_wait();
  //turn left to 180 degrees at 90 speed, then wait until the robot is done with the task
  chassis.pid_drive_set(29_in,127, false, 180);
  chassis.pid_wait();
  //drive forward 29 inches at 70 speed, then wait until the robot is done with the task, end at robot facing 180 degrees
  chassis.pid_turn_set(270_deg, 127, false);
  chassis.pid_wait();
  //turn left to 270 degrees at 70 speed, then wait until the robot is done with the task
  intakePiston.set_value(true);
  //extend piston to release the "tongue" mechanism so that the robot can intake blocks from matchloader
  chassis.pid_drive_set(16_in, 127, false, 180);
  chassis.pid_wait();
  //drive forward 9 inches at full speed, then wait until the robot is done with the task, end at robot facing 180 degrees
  chassis.pid_drive_set(-4_in, 127,  false, 180);
  chassis.pid_wait();
  //wiggle back and forth to make the matchloading process faster 
  chassis.pid_drive_set(-34_in, 127,  true, 270);
  chassis.pid_wait();
  //drive backward 34 inches at full speed, then wait until the robot is done with the task, 
  // end at robot facing 270 degrees. robot should be in high goal position for scoring
  liftMotor.move(127);
  intakeMotor.move(127);
  hoodMotor.move(127);
  //start the lift, intake, and hood motors to score the blocks we just picked up into the high goal
  pros::delay(7000);
  //wait for 7 seconds to make sure all the blocks are scored before the program ends.
  //in a real autonomous period this will run until the end of the period,
  //but for testing purposes we need to do this so the robot keeps running the motors
  //for 7 seconds before it ends the autonomous function
}

// Autonomous routine for scoring high goals from the left side
void leftSideHighGoal() {
  
  chassis.odom_xyt_set(-61_in, 16.5_in, 90_deg);
  //start to the left of the parking zone paralell to it and touching wall
  intakePiston.set_value(false);
  //retract piston
  chassis.pid_drive_set(14_in, 127, 90);
  chassis.pid_wait();
  //drive forward 14 inches at full speed, then wait until the robot is done with the task
  chassis.pid_drive_set(12_in, 45, true, 90);
  chassis.pid_wait();
  //drive forward 12 inches at 45 speed (keep going forward but slow down), then wait until the robot is done with the task
  chassis.pid_turn_set(55_deg, 127);
  chassis.pid_wait();
  //turn right to 55 degrees at 90 speed, then wait until the robot is done with the task
  liftMotor.move(127);
  intakeMotor.move(127);
  //start the intake motors to intake the balls we are about to go pick up
  chassis.pid_drive_set(26_in, 70, true, 45);
  chassis.pid_wait();
  //drive forward 26 inches at 40 speed, then wait until the robot is done with the task, end at robot facing 45 degrees
  chassis.pid_drive_set(-26_in, 120, true, 45);
  chassis.pid_wait();
  //drive backward 26 inches at 50 speed, then wait until the robot is done with the task, end at robot facing 45 degrees
  //correct till here
  chassis.pid_turn_set(90_deg, 127);
  chassis.pid_wait();
  //turn left to 90 degrees at 90 speed, then wait until the robot is done with the task
  chassis.pid_drive_set(-10_in, 127, true, 90);
  chassis.pid_wait();
  //drive backward 10 inches at 90 speed, then wait until the robot is done with the task, end at robot facing 90 degrees
  chassis.pid_turn_set(0_deg, 127);
  chassis.pid_wait();
  //turn left to 0degrees at 90 speed, then wait until the robot is done with the task
  chassis.pid_drive_set(29_in, 120, true, 90);
  chassis.pid_wait();
  //drive forward 29 inches at 70 speed, then wait until the robot is done with the task, end at robot facing 90 degrees
  chassis.pid_turn_set(270_deg, 120);
  chassis.pid_wait();
  //turn left to 270 degrees at 70 speed, then wait until the robot is done with the task
  intakePiston.set_value(true);
  //extend piston to release the "tongue" mechanism so that the robot can intake blocks from matchloader
  chassis.pid_drive_set(17_in, 100, true, 180);
  chassis.pid_wait();
  //drive forward 13 inches at full speed, then wait until the robot is done with the task, end at robot facing 180 degrees
  chassis.pid_drive_set(-4_in, 127, true, 180);
  chassis.pid_wait();
  chassis.pid_drive_set(4_in, 127, true, 180);
  chassis.pid_wait();
  //wiggle back and forth to make the matchloading process faster 
  pros::delay(700);
  //wait for 0.7 seconds to let a few more blocks be loaded before backing up
  chassis.pid_drive_set(-34_in, 90, true, 180);
  chassis.pid_wait();
  //drive backward 34 inches at 60 speed, then wait until the robot is done with the task, 
  // end at robot facing 180 degrees. robot should be in high goal position for scoring
  liftMotor.move(127);
  intakeMotor.move(127);  
  hoodMotor.move(127);
  //start the lift, intake, and hood motors to score the blocks we just picked up into the high goal
  pros::delay(5000);
  //wait for 5 seconds to make sure all the blocks are scored before the program ends.
  //in a real autonomous period this will run until the end of the period, 
  //but for testing purposes we need to do this so the robot keeps running the motors 
  //for 5 seconds before it ends the auto
  /*
  chassis.odom_xyt_set(-61_in, -16.5_in, 270_deg);
  //start to the right of the parking zone paralell to it and touching wall
  intakePiston.set_value(false);
  //retract piston
  chassis.pid_drive_set(14_in, 127, false, 270);
  chassis.pid_wait();
  //drive forward 14 inches at full speed, then wait until the robot is done with the task
  chassis.pid_drive_set(18_in, 127, false, 270);
  chassis.pid_wait();
  //drive forward 12 inches at 45 speed (keep going forward but slow down), then wait until the robot is done with the task
  chassis.pid_turn_set(315_deg, 127, false);
  chassis.pid_wait();
  //turn left to 125 degrees at full speed, then wait until the robot is done with the task
  liftMotor.move(127);
  intakeMotor.move(127);
  //start the intake motors to intake the balls we are about to go pick up
  chassis.pid_drive_set(20_in, 90, false, 50);
  chassis.pid_wait();
  //drive forward 22 inches at 40 speed, then wait until the robot is done with the task, end at robot facing 135 degrees
  chassis.pid_drive_set(-20_in, 127, false, 50);
  chassis.pid_wait();
  //drive backward 22 inches at full speed, then wait until the robot is done with the task, end at robot facing 135 degrees
  chassis.pid_turn_set(90_deg, 127, false);
  chassis.pid_wait();
  //turn left to 90 degrees at 90 speed, then wait until the robot is done with the task
  chassis.pid_drive_set(-10_in, 127, false, 90);
  chassis.pid_wait();
  //drive backward 10 inches at 100 speed, then wait until the robot is done with the task, end at robot facing 90 degrees
  chassis.pid_turn_set(180_deg, 127, false);
  chassis.pid_wait();
  //turn left to 180 degrees at 90 speed, then wait until the robot is done with the task
  chassis.pid_drive_set(29_in,127, false, 90);
  chassis.pid_wait();
  //drive forward 29 inches at 70 speed, then wait until the robot is done with the task, end at robot facing 180 degrees
  chassis.pid_turn_set(270_deg, 127, false);
  chassis.pid_wait();
  //turn left to 270 degrees at 70 speed, then wait until the robot is done with the task
  intakePiston.set_value(true);
  //extend piston to release the "tongue" mechanism so that the robot can intake blocks from matchloader
  chassis.pid_drive_set(16_in, 127, false, 90);
  chassis.pid_wait();
  //drive forward 9 inches at full speed, then wait until the robot is done with the task, end at robot facing 180 degrees
  chassis.pid_drive_set(-4_in, 127,  false, 180);
  chassis.pid_wait();
  //wiggle back and forth to make the matchloading process faster 
  chassis.pid_drive_set(-34_in, 127,  true, 90);
  chassis.pid_wait();
  //drive backward 34 inches at full speed, then wait until the robot is done with the task, 
  // end at robot facing 270 degrees. robot should be in high goal position for scoring
  liftMotor.move(127);
  intakeMotor.move(127);
  hoodMotor.move(127);
  //start the lift, intake, and hood motors to score the blocks we just picked up into the high goal
  pros::delay(7000);
  //wait for 7 seconds to make sure all the blocks are scored before the program ends.
  //in a real autonomous period this will run until the end of the period,
  //but for testing purposes we need to do this so the robot keeps running the motors
  //for 7 seconds before it ends the autonomous function
  */
}

// Autonomous routine for skills challenge (multiple goals and actions)
void autonSkills(){
  chassis.odom_xyt_set(-61_in, -16.5_in, 90_deg);
  //start to the right of the parking zone paralell to it and touching wall
  intakePiston.set_value(false);
  //retract piston
  chassis.pid_drive_set(14_in, 127, 90);
  chassis.pid_wait();
  //drive forward 14 inches at full speed, then wait until the robot is done with the task
  chassis.pid_drive_set(12_in, 70, true, 90);
  chassis.pid_wait();
  //drive forward 12 inches at 70 speed (keep going forward but slow down), then wait until the robot is done with the task
  chassis.pid_turn_set(125_deg, 127);
  chassis.pid_wait();
  //turn left to 125 degrees at full speed, then wait until the robot is done with the task
  liftMotor.move(127);
  intakeMotor.move(127);
  //start the intake motors to intake the balls we are about to go pick up
  chassis.pid_drive_set(20_in, 85, true, 135);
  chassis.pid_wait();
  //drive forward 20 inches at 85 speed, then wait until the robot is done with the task, end at robot facing 135 degrees
  chassis.pid_drive_set(-20_in, 127, true, 135);
  chassis.pid_wait();
  //drive backward 20 inches at full speed, then wait until the robot is done with the task, end at robot facing 135 degrees
  chassis.pid_turn_set(90_deg, 127);
  chassis.pid_wait();  
  //turn left to 90 degrees at full speed, then wait until the robot is done with the task
  intakePiston.set_value(true);
  //extend piston to release the "tongue" mechanism so that the robot can intake blocks from matchloader
  chassis.pid_drive_set(-10_in, 127, true, 90);
  chassis.pid_wait();
  //drive backward 10 inches at full speed, then wait until the robot is done with the task, end at robot facing 90 degrees
  chassis.pid_turn_set(180_deg, 127);
  chassis.pid_wait();
  //turn left to 180 degrees at full speed, then wait until the robot is done with the task
  chassis.pid_drive_set(29_in, 100, true, 180);
  chassis.pid_wait();
  //drive forward 29 inches at full speed, then wait until the robot is done with the task, end at robot facing 180 degrees
  intakePiston.set_value(true);
  //make sure piston is extended so we can keep using the "tongue" for loading
  chassis.pid_turn_set(270_deg, 127);
  chassis.pid_wait();
  //turn left to 270 degrees at full speed, then wait until the robot is done with the task
  chassis.pid_drive_set(12_in, 127, true, 180);
  chassis.pid_wait();
  //drive forward 12 inches at full speed, then wait until the robot is done with the task, end at robot facing 180 degrees
  chassis.pid_drive_set(-4_in, 127, true, 180);
  chassis.pid_wait();
  chassis.pid_drive_set(4_in, 127, true, 180);
  chassis.pid_wait();
  chassis.pid_drive_set(-4_in, 127, true, 180);
  chassis.pid_wait();
  //wiggle back and forth to help with the matchloading process
  pros::delay(500);
  //wait for 0.5 seconds to let a few more blocks be loaded before backing up
  chassis.pid_drive_set(-30_in, 127, true, 270);
  intakePiston.set_value(false);
  chassis.pid_wait();
  //drive backward 30 inches at full speed, then wait until the robot is done with the task, 
  //end at robot facing 270 degrees and retract piston to expand the matchloading mechanism
  liftMotor.move(127);
  intakeMotor.move(127);  
  hoodMotor.move(127);
  //start the lift, intake, and hood motors to score the blocks we just picked up into the high goal
  pros::delay(5000);
  //wait for 5 seconds to make sure all the blocks are scored before moving to the next part of skills
  intakePiston.set_value(true);
  //extend piston again so we can use the "tongue" for the next loading sequence
  chassis.pid_drive_set(23_in, 127, true, 270);
  chassis.pid_wait();
  //drive forward 23 inches at full speed, then wait until the robot is done with the task, end at robot facing 270 degrees
  liftMotor.move(127);
  intakeMotor.move(127);  
  hoodMotor.move(0);
  //keep lift and intake running but stop the hood so we are just collecting, not scoring yet
  chassis.pid_drive_set(9_in, 100, true, 180);
  chassis.pid_wait();
  //drive forward 9 inches at 100 speed, then wait until the robot is done with the task, end at robot facing 180 degrees
  chassis.pid_drive_set(-3_in, 127, true, 180);
  chassis.pid_wait();
  chassis.pid_drive_set(3_in, 127, true, 180);
  chassis.pid_wait();
  chassis.pid_drive_set(-3_in, 127, true, 180);
  chassis.pid_wait();
  //small wiggle to help load more blocks
  pros::delay(500);
  //wait for 0.5 seconds to finish loading before backing up
  chassis.pid_drive_set(-30_in, 60, true, 270);
  intakePiston.set_value(false);
  chassis.pid_wait();
  //drive backward 30 inches at 60 speed, then wait until the robot is done with the task,
  //end at robot facing 270 degrees and retract piston to stow the "tongue"
  liftMotor.move(127);
  intakeMotor.move(127);  
  hoodMotor.move(127);
  //start the lift, intake, and hood motors again to score the newly collected blocks
  pros::delay(5000);
  //wait for 5 seconds to make sure all the blocks are scored before moving on
  chassis.pid_drive_set(11_in, 127, true, 270);
  chassis.pid_wait();
  //drive forward 11 inches at full speed, then wait until the robot is done with the task, end at robot facing 270 degrees
  liftMotor.move(127);
  intakeMotor.move(127);  
  hoodMotor.move(0);
  //keep lift and intake on but stop hood again to prepare for driving
  chassis.pid_turn_set(0_deg, 90);
  chassis.pid_wait();
  //turn left to 0 degrees at 90 speed, then wait until the robot is done with the task
  chassis.pid_drive_set(93_in, 100, true, 0);
  chassis.pid_wait();
  //drive forward 93 inches at full speed, then wait until the robot is done with the task, end at robot facing 0 degrees
  //this 93 inches should get you to the other side of the field near the next set of blocks to load
  chassis.pid_turn_set(270_deg, 90);
  chassis.pid_wait();
  //turn left to 270 degrees at 90 speed, then wait until the robot is done with the task
  chassis.pid_drive_set(-15_in, 85, true, 90);
  chassis.pid_wait();
  //drive backward 15 inches at 85 speed (relative to your pathing), then wait until the robot is done with the task
  intakePiston.set_value(true);
  //extend piston to get ready for another matchloading/collect sequence
  chassis.pid_drive_set(26_in, 127, true, 270);
  chassis.pid_wait();
  //drive forward 26 inches at full speed, then wait until the robot is done with the task, end at robot facing 270 degrees
  pros::delay(700);
  //wait for 0.7 seconds to let more blocks load
  chassis.pid_drive_set(-2_in, 127, true, 270);
  chassis.pid_wait();
  chassis.pid_drive_set(2_in, 127, true, 270);
  chassis.pid_wait();
  chassis.pid_drive_set(-34_in, 100, true, 270);
  chassis.pid_wait();
  //wiggle slightly then drive backward 34 inches at full speed, then wait until the robot is done with the task,
  //robot should be in position to score again
  intakePiston.set_value(false);
  //retract piston to stow the "tongue" so it does not interfere while scoring
  liftMotor.move(127);
  intakeMotor.move(127);
  hoodMotor.move(127);
  //start lift, intake, and hood motors to score the blocks into the goal
  pros::delay(5000);
  //wait for 5 seconds to finish scoring before the final sequence
  liftMotor.move(127);
  intakeMotor.move(127);
  hoodMotor.move(0);
  //keep lift and intake on but turn off hood as we move back to load again
  intakePiston.set_value(true);
  //extend piston again to prepare for another loading cycle
  chassis.pid_drive_set(34_in, 100, true, 270);
  chassis.pid_wait();
  //drive forward 34 inches at full speed, then wait until the robot is done with the task, end at robot facing 270 degrees
  chassis.pid_drive_set(-3_in, 127, true, 270);
  chassis.pid_wait();
  chassis.pid_drive_set(3_in, 127, true, 270);
  chassis.pid_wait();
  chassis.pid_drive_set(-3_in, 127, true, 270);
  chassis.pid_wait();
  chassis.pid_drive_set(3_in, 127, true, 270);
  chassis.pid_wait();
  //wiggle back and forth to speed up the last bit of loading
  chassis.pid_drive_set(-34_in, 100, true, 270);
  chassis.pid_wait(); 
  //drive backward 34 inches at full speed, then wait until the robot is done with the task,
  //robot should again be in a scoring position
  intakePiston.set_value(false);
  //retract piston to stow the "tongue" for final scoring
  liftMotor.move(127);
  intakeMotor.move(127);
  hoodMotor.move(127);
  //run lift, intake, and hood motors to score the final set of blocks into the goal
  pros::delay(5000);
  //wait for 5 seconds to make sure all remaining blocks are scored before the skills run ends
}