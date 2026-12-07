#include "rw-config.h"
#include <cmath>

// Modify autonomous, driver, or pre-auton code below. src/main.cpp calls these.

void runAutonomous() {
  // Runs the routine picked on the Brain screen (or with the controller arrows while disabled).
  // Add routines to the list in runPreAutonomous() below.
  runSelectedAuton();
}

// Controller sticks read -127 to 127; RW's driver functions take -100 to 100
double stick(pros::controller_analog_e_t axis) {
  return controller_1.get_analog(axis) * 100.0 / 127.0;
}

void runDriver() {
  stopChassis(pros::MotorBrake::coast);
  heading_correction = false;
  lift.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
  claw_motor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  four_bar.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  bool claw_forward = false;
  bool four_bar_moving = false;
  int four_bar_direction = -1;
  int resistance_ticks = 0;

  while (true) {
    if (controller_1.get_digital(pros::E_CONTROLLER_DIGITAL_A)) {
      stopChassis(pros::MotorBrake::hold);
      claw_motor.brake();
      lift.brake();
      four_bar.brake();
      four_bar_moving = false;
      resistance_ticks = 0;
      pros::delay(10);
      continue;
    }

    // default tank drive or replace it with your preferred driver code here:
    driverTank(stick(pros::E_CONTROLLER_ANALOG_LEFT_Y), stick(pros::E_CONTROLLER_ANALOG_RIGHT_Y));
    // Arcade on the left stick:           driverArcade(stick(pros::E_CONTROLLER_ANALOG_LEFT_Y), stick(pros::E_CONTROLLER_ANALOG_LEFT_X));
    // Split arcade (left fwd, right turn): driverArcade(stick(pros::E_CONTROLLER_ANALOG_LEFT_Y), stick(pros::E_CONTROLLER_ANALOG_RIGHT_X));
    // X-drive, mecanum or H-drive:         driverHolonomic(stick(pros::E_CONTROLLER_ANALOG_LEFT_Y), stick(pros::E_CONTROLLER_ANALOG_LEFT_X),
    //                                                     stick(pros::E_CONTROLLER_ANALOG_RIGHT_X));  (or driverFieldCentric)
    // Tune feel with driver_curve and driver_deadband in src/rw-config.cpp


    if (controller_1.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1)) {
      claw_forward = !claw_forward;
      if (claw_forward) {
        claw_motor.move_voltage(12000); // Move the claw motor forward at full voltage
      } else {
        claw_motor.move_voltage(-12000); // Move the claw motor backward at full voltage
      }
    }

    if (controller_1.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L2)) {
      if (four_bar_moving) {
        four_bar.brake(); // Stop the four-bar motor if its currently moving
        four_bar_moving = false;
        resistance_ticks = 0;
      } else {
        four_bar_moving = true; // start the four-bar motor if its not moving
        resistance_ticks = 0;
        four_bar.move_voltage(four_bar_direction * 12000);
      }
    }

    if (four_bar_moving) {
      const double velocity = four_bar.get_actual_velocity();
      const int32_t current = four_bar.get_current_draw();

      if (current >= 1800 && velocity >= -5 && velocity <= 5) {
        resistance_ticks++;
        if (resistance_ticks >= 15) {
          four_bar.brake();
          four_bar_moving = false;
          four_bar_direction = -four_bar_direction;
        }
      } else {
        resistance_ticks = 0;
      }
    }

    if (controller_1.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
      lift.move_voltage(12000);
    } else if (controller_1.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
      lift.move_voltage(-12000);
    } else {
      lift.move_voltage(0);
    }

    pros::delay(10);
  }
}

void runPreAutonomous() {
  // Calibrate the inertial sensor and wait for it (about 2 seconds)
  inertial_sensor.reset(true);

  // X-drive or mecanum: useHolonomicDrive(left_front, right_front, left_back, right_back);
  // H-drive: useHDrive(strafe_motor);   (see the docs: Guide > Drive Types)

  // odom tracking (picks the setup from using_horizontal_tracker / using_vertical_tracker)
  startOdometry();

  // Optional: MCL uses the distance sensors to keep odometry from drifting while driving.
  // Needs field-centered coordinates, so start each auton with setPose() at the real field position.
  startMcl();

  // Autonomous routines for the selector, in the order they appear on the Brain screen
  addAuton("Tuning Test", exampleAuton);
  addAuton("RW Skills Copy", translatedSkillsAuton);
  addAuton("Drive Calibration", calibrateDrive);  // For the simulator (see the docs: Simulator > Calibrating)
  startAutonSelector();
}
