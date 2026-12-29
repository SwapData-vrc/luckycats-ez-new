#include <type_traits>
#include "main.h"
#include "pros/rtos.hpp"
#include "subsystems.hpp"

/////
// For installation, upgrading, documentations, and tutorials, check out our website!
// https://ez-robotics.github.io/EZ-Template/
/////

// These are out of 127
int DRIVE_SPEED = 127;
int TURN_SPEED = 127;
int SWING_SPEED = 127;

///
// Constants
///
void default_constants() {
  // P, I, D, and Start I
  chassis.pid_drive_constants_set(8, 0.0, 25);           // Fwd/rev constants, used for odom and non odom motions
  chassis.pid_heading_constants_set(8.8, 0.0, 35);       // Holds the robot straight while going forward without odom
  chassis.pid_turn_constants_set(6.5, 0.0, 48, 15);      // Turn in place constants
  chassis.pid_swing_constants_set(6, 0.0, 65);           // Swing constants
  chassis.pid_odom_angular_constants_set(10, 0.0, 0);    // Angular control for odom motions
  chassis.pid_odom_boomerang_constants_set(10, 0.0, 0);  // Angular control for boomerang motions

  // Exit conditions
  chassis.pid_turn_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 500_ms);
  chassis.pid_swing_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 500_ms);
  chassis.pid_drive_exit_condition_set(90_ms, 1_in, 250_ms, 3_in, 500_ms, 500_ms);
  chassis.pid_odom_turn_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 750_ms);
  chassis.pid_odom_drive_exit_condition_set(90_ms, 1_in, 250_ms, 3_in, 500_ms, 750_ms);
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


bool claw_detect() {
int mm = ClawDist.get();
double inches = mm / 25.4;

bool reading_valid = false;
if (mm > 0 && mm != PROS_ERR) {
  reading_valid = true;
}

if (reading_valid && inches < 2.5) {
  claw_open = false;
  Claw.set(false);
  return true;
}

return false;
}


bool claw_grab(int timeout_ms) {
uint32_t stop = pros::millis() + timeout_ms;

while (pros::millis() < stop) {
  if (claw_detect()) {
    return true;
  }
  pros::delay(10);
}

printf("claw_grab: nothing within 2.5 in after %d ms\n", timeout_ms);
return false;
}

  

void skills() {
  Claw.set(false);
lift.move_absolute(480, 127);
LeftToggle.set(true);
RightToggle.set(true);
pros::delay(150);
chassis.pid_drive_set(-8.7, DRIVE_SPEED);
chassis.pid_wait_quick_chain();
chassis.pid_turn_set(90_deg, 127);
chassis.pid_wait_quick_chain();
chassis.pid_drive_set(-14.6, DRIVE_SPEED);
chassis.pid_wait_quick_chain();
//score preload
lift.move_absolute(0,127);
pros::delay(150);
Claw.set(true);
chassis.odom_xyt_set(0,0,0);

chassis.pid_turn_set(22, 127);
chassis.pid_wait_quick_chain();

lift.move_absolute(425, 127);
chassis.pid_drive_set(11.5, 127);
chassis.pid_wait_quick_chain();
chassis.pid_turn_set(-90, 127);
chassis.pid_wait_quick_chain();

chassis.pid_drive_set(-10.5, 50);
chassis.pid_wait_quick_chain();
Claw.set(false);
lift.move_absolute(1100, 127);
chassis.pid_drive_set(-20, 127);
chassis.pid_wait_quick_chain();

/*
chassis.pid_turn_set(60_deg, 127);
chassis.pid_wait_quick_chain();
chassis.pid_drive_set(8, DRIVE_SPEED);
chassis.pid_wait_quick_chain();
Claw.set(false);
chassis.odom_xyt_set(0,0,0);
chassis.pid_turn_set(-90_deg, 127);
chassis.pid_wait_quick_chain();
*/
}




//400 Preload
//800  1
//1200  2
//1563  3
//2000  4
//2400  5



void nearside2() {

Claw.set(true);
chassis.pid_swing_set(RIGHT_SWING, 45, 127);
pros::delay(350);
chassis.pid_drive_set(6.5,127);
pros::delay(320);
Flipper.move(127);
pros::delay(150);
Flipper.move(0);
chassis.pid_drive_set(-9,127);
pros::delay(250);
Claw.set(false);
chassis.odom_xyt_set(0,0,0);
chassis.pid_turn_set(-90_deg, 127);
chassis.pid_wait_quick_chain();

lift.move_absolute(900, 127);
chassis.pid_swing_set(ez::RIGHT_SWING, 180, 127);
chassis.pid_wait_quick_chain();

LeftToggle.set(true);

RightToggle.set(true);
chassis.odom_xyt_set(0,0,0);


pros::delay(250);

chassis.pid_drive_set(-3, DRIVE_SPEED);
chassis.pid_wait_quick_chain();
chassis.pid_turn_set(65, 127);
chassis.pid_wait_quick_chain();
chassis.pid_drive_set(-13.7, DRIVE_SPEED);
pros::delay(650);
lift.move_absolute(0,127);
chassis.pid_turn_set(90, 127);
pros::delay(400);
//score as set


Claw.set(true);
chassis.odom_xyt_set(0,0,0);

chassis.pid_turn_set(60_deg, 127);
chassis.pid_wait_quick_chain();
chassis.pid_drive_set(5.5, DRIVE_SPEED);
chassis.pid_wait_quick_chain();
Claw.set(true);
chassis.odom_xyt_set(0,0,0);
chassis.pid_turn_set(-90_deg, 127);
chassis.pid_wait_quick_chain();
chassis.pid_drive_set(-13.8, 80);
chassis.pid_wait_until(-11.8);
DRIVE_SPEED = 40;
chassis.pid_wait_quick_chain();

Claw.set(false);
lift.move_absolute(1200,127);
DRIVE_SPEED = 127;
chassis.pid_turn_set(20_deg, 127);
chassis.pid_wait_quick_chain();

chassis.pid_drive_set(-19, DRIVE_SPEED);
chassis.pid_wait_quick_chain();
lift.move_absolute(0,100);
Claw.set(true);
pros::delay(100);




chassis.pid_turn_set(83_deg, 127);
chassis.pid_wait_quick_chain();
chassis.pid_drive_set(5.5, DRIVE_SPEED);
chassis.pid_wait_quick_chain();
Claw.set(true);
chassis.odom_xyt_set(0,0,0);
chassis.pid_turn_set(-90_deg, 127);
chassis.pid_wait_quick_chain();
chassis.pid_drive_set(-13.8, 80);
chassis.pid_wait_until(-12.2);
DRIVE_SPEED = 40;
Claw.set(false);
lift.move_absolute(1563,127);
chassis.pid_wait_quick_chain();
DRIVE_SPEED = 127;

chassis.pid_turn_set(43_deg, 127);
chassis.pid_wait_quick_chain();

chassis.pid_drive_set(-19, DRIVE_SPEED);
chassis.pid_wait_quick_chain();
lift.move_absolute(0,100);
Claw.set(true);
pros::delay(200);



}
