#include "main.h"
#include "screen.hpp"
#include "pros/misc.h"
#include <cstdint>

/////
// For installation, upgrading, documentations, and tutorials, check out our website!
// https://ez-robotics.github.io/EZ-Template/
/////

double liftpos = 0.0;

bool winch_running = false;
bool winch_done = false;
int winch_loaded = 0;
uint32_t winch_start = 0;
uint32_t winch_stop = 0;

// Chassis constructor
ez::Drive chassis(
    // These are your drive motors, the first motor is used for sensing!
    {-14, 15, -16},     // Left Chassis Ports (negative port will reverse it!)
    {11, -12, 13},  // Right Chassis Ports (negative port will reverse it!)

    21,      // IMU Port
    2.75,  // Wheel Diameter (Remember, 4" wheels without screw holes are actually 4.125!)
    450);   // Wheel RPM = cartridge * (motor gear / wheel gear)

// Uncomment the trackers you're using here!
// - `8` and `9` are smart ports (making these negative will reverse the sensor)
//  - you should get positive values on the encoders going FORWARD and RIGHT
// - `2.75` is the wheel diameter
// - `4.0` is the distance from the center of the wheel to the center of the robot
ez::tracking_wheel horiz_tracker(-6, 2.75, -2.34);  // This tracking wheel is perpendicular to the drive wheels
ez::tracking_wheel vert_tracker(5, 2, 0.00);   // This tracking wheel is parallel to the drive wheels



/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize() {
  // Print our branding over your terminal :D
  ez::ez_template_print();

  pros::delay(500);  // Stop the user from doing anything while legacy ports configure

  lift.tare_position_all();

  // Look at your horizontal tracking wheel and decide if it's in front of the midline of your robot or behind it
  //  - change `back` to `front` if the tracking wheel is in front of the midline
  //  - ignore this if you aren't using a horizontal tracker
   chassis.odom_tracker_back_set(&horiz_tracker);
  // Look at your vertical tracking wheel and decide if it's to the left or right of the center of the robot
  //  - change `left` to `right` if the tracking wheel is to the right of the centerline
  //  - ignore this if you aren't using a vertical tracker
   chassis.odom_tracker_left_set(&vert_tracker);

  // Configure your chassis controls
  chassis.opcontrol_curve_buttons_toggle(false);   // Enables modifying the controller curve with buttons on the joysticks
  chassis.opcontrol_drive_activebrake_set(0.0);   // Sets the active brake kP. We recommend ~2.  0 will disable.
  chassis.opcontrol_curve_default_set(0.0, 0.0);  // Defaults for curve. If using tank, only the first parameter is used. (Comment this line out if you have an SD card!)

  // Set the drive to your own constants from autons.cpp!
  default_constants();

  // These are already defaulted to these buttons, but you can change the left/right curve buttons here!
  // chassis.opcontrol_curve_buttons_left_set(pros::E_CONTROLLER_DIGITAL_LEFT, pros::E_CONTROLLER_DIGITAL_RIGHT);  // If using tank, only the left side is used.
  // chassis.opcontrol_curve_buttons_right_set(pros::E_CONTROLLER_DIGITAL_Y, pros::E_CONTROLLER_DIGITAL_A);

  chassis.initialize();
  screen::init();
  master.rumble(chassis.drive_imu_calibrated() ? "." : "---");
}

/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled() {
  // . . .
}

/**
 * Runs after initialize(), and before autonomous when connected to the Field
 * Management System or the VEX Competition Switch. This is intended for
 * competition-specific initialization routines, such as an autonomous selector
 * on the LCD.
 *
 * This task will exit when the robot is enabled and autonomous or opcontrol
 * starts.
 */
void competition_initialize() {
  // . . .
}

/**
 * Runs the user autonomous code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the autonomous
 * mode. Alternatively, this function may be called in initialize or opcontrol
 * for non-competition testing purposes.
 *
 * If the robot is disabled or communications is lost, the autonomous task
 * will be stopped. Re-enabling the robot will restart the task, not re-start it
 * from where it left off.
 */
void autonomous() {
  chassis.pid_targets_reset();                // Resets PID targets to 0
  chassis.drive_imu_reset();                  // Reset gyro position to 0
  chassis.drive_sensor_reset();               // Reset drive sensors to 0
  chassis.odom_xyt_set(0_in, 0_in, 0_deg);    // Set the current position, you can start at a specific position with this
  chassis.drive_brake_set(MOTOR_BRAKE_HOLD);  // Set motors to hold.  This helps autonomous consistency

  /*
  Odometry and Pure Pursuit are not magic

  It is possible to get perfectly consistent results without tracking wheels,
  but it is also possible to have extremely inconsistent results without tracking wheels.
  When you don't use tracking wheels, you need to:
   - avoid wheel slip
   - avoid wheelies
   - avoid throwing momentum around (super harsh turns, like in the example below)
  You can do cool curved motions, but you have to give your robot the best chance
  to be consistent
  */

  screen::run_selected();
}

/**
 * Gives you some extras to run in your opcontrol:
 * - run your autonomous routine in opcontrol by pressing DOWN and B
 *   - to prevent this from accidentally happening at a competition, this
 *     is only enabled when you're not connected to competition control.
 * - gives you a GUI to change your PID values live by pressing X
 */
void ez_template_extras() {
  // Only run this when not connected to a competition switch
  if (!pros::competition::is_connected()) {
    // PID Tuner
    // - after you find values that you're happy with, you'll have to set them in auton.cpp

    // Enable / Disable PID Tuner
    //  When enabled:
    //  * use A and Y to increment / decrement the constants
    //  * use the arrow keys to navigate the constants

    // Trigger the selected autonomous routine
    if (master.get_digital(DIGITAL_B) && master.get_digital(DIGITAL_DOWN)) {
      pros::motor_brake_mode_e_t preference = chassis.drive_brake_get();
      autonomous();
      chassis.drive_brake_set(preference);
    }

    // Allow PID Tuner to iterate
    chassis.pid_tuner_iterate();
  }

  // Disable PID Tuner when connected to a comp switch
  else {
    if (chassis.pid_tuner_enabled())
      chassis.pid_tuner_disable();
  }
}

/**
 * Runs the operator control code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the operator
 * control mode.
 *
 * If no competition control is connected, this function will run immediately
 * following initialize().
 *
 * If the robot is disabled or communications is lost, the
 * operator control task will be stopped. Re-enabling the robot will restart the
 * task, not resume it from where it left off.
 */
void opcontrol() {
  // This is preference to what you like to drive on
  chassis.drive_brake_set(MOTOR_BRAKE_COAST);

  while (true) {
    // Gives you some extras to make EZ-Template ezier
    ez_template_extras();

    //chassis.opcontrol_tank();  // Tank control
    chassis.opcontrol_arcade_standard(ez::SPLIT);   // Standard split arcade
    // chassis.opcontrol_arcade_standard(ez::SINGLE);  // Standard single arcade
    // chassis.opcontrol_arcade_flipped(ez::SPLIT);    // Flipped split arcade
    // chassis.opcontrol_arcade_flipped(ez::SINGLE);   // Flipped single arcade

    // . . .
    // Put more user control code here!
    // . . .
    /*
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) {
      flipper.set(!flipper.get());
    }

    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R2)) {
      PtO.set(!PtO.get());
    }

    if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
      lift.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);
      lift.move(127);
    } else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
      const auto lift_positions = lift.get_position_all();
      if (lift_positions.size() == 2 && lift_positions[0] > 0 && lift_positions[1] > 0) {
        lift.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
        lift.move(-127);
      } else {
        lift.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
        lift.move(0);
      }
    } else {
      lift.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
      lift.move(0);
    }

    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
      claw_reverse = !claw_reverse;
      claw_control_active = true;
    }

    if (!claw_control_active) {
      claw.move(0);
    } else {
      claw.move(claw_reverse ? -127 : 127);
    }

    const int toggle_direction = PtO.get() ? 1 : -1;
    if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
      toggle.move(127 * toggle_direction);
    } else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
      toggle.move(-127 * toggle_direction);
    } else {
      toggle.move(0);
    }
*/
//auto grab

if (master.get_digital(pros::E_CONTROLLER_DIGITAL_X)) {
  claw_detect();
}


liftpos = lift.get_position();


//LIFT
if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
lift.move(127);
lift.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);



}

else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {

  lift.move(-127);
  lift.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);


}

else {

  lift.move(0);
}


if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
  if (claw_open) {
    claw_open = false;
  } else {
    claw_open = true;
  }
}

if (claw_open) {
  Claw.set(true);
} else {
  Claw.set(false);
}


if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R1)) {
  if (left_toggle_on) {
    left_toggle_on = false;
  } else {
    left_toggle_on = true;
  }
}

if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R2)) {
  if (right_toggle_on) {
    right_toggle_on = false;
  } else {
    right_toggle_on = true;
  }
}


int toggle_dist_mm = ToggleDist.get();
double toggle_dist_inches = toggle_dist_mm / 25.4;

bool toggle_dist_valid = false;
if (toggle_dist_mm > 0 && toggle_dist_mm != PROS_ERR) {
  toggle_dist_valid = true;
}

bool toggle_sees_target = false;
if (toggle_dist_valid && toggle_dist_inches < 7.5) {
  toggle_sees_target = true;
}

bool a_toggle_retracted = false;
if (left_toggle_on == false || right_toggle_on == false) {
  a_toggle_retracted = true;
}

if (toggle_sees_target && a_toggle_retracted) {
  left_toggle_on = true;
  right_toggle_on = true;
}


if (left_toggle_on) {
  LeftToggle.set(true);
} else {
  LeftToggle.set(false);
}

if (right_toggle_on) {
  RightToggle.set(true);
} else {
  RightToggle.set(false);
}


//lift auto winch
/*
if (liftpos > 40) {
  winch_done = false;
}

if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L1) ||
    master.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
  winch_running = false;
}
else if (liftpos < 20 && winch_done == false && winch_running == false) {
  winch_running = true;
  winch_loaded = 0;
  winch_start = pros::millis();
  winch_stop = winch_start + 3000;
}

if (winch_running) {
  lift.move(-30);

  if (pros::millis() - winch_start > 150) {
    if (lift.get_torque() >= 0.3) {
      winch_loaded += 10;
    } else {
      winch_loaded = 0;
    }
  }

  if (winch_loaded >= 60 || pros::millis() > winch_stop) {
    lift.move(0);
    winch_running = false;
    winch_done = true;
  }
}
*/



    pros::delay(ez::util::DELAY_TIME);  // This is used for timer calculations!  Keep this ez::util::DELAY_TIME
  }
}


