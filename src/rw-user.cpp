#include "pros/abstract_motor.hpp"
#include "pros/rtos.hpp"
#include "rw-config.h"
#include <cmath>
#include <cstdint>

// Modify autonomous, driver, or pre-auton code below. src/main.cpp calls these.


void runAutonomous() {
  four_bar.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  four_bar.brake();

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
  lift.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);
  claw_motor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  four_bar.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  bool claw_open = false;
  bool claw_motion_active = false;
  bool claw_stall_detection = false;
  bool claw_stall_timer_active = false;
  bool cascade_hold_active = false;
  std::uint32_t claw_move_started = 0;
  std::uint32_t claw_stall_started = 0;
  const std::uint32_t claw_startup_ms = 200;
  const std::uint32_t claw_stall_ms = 100;
  const std::uint32_t claw_timeout_ms = 1500;
  const double claw_stall_velocity_rpm = 5;

  while (true) {
    if (controller_1.get_digital(pros::E_CONTROLLER_DIGITAL_A)) {
      stopChassis(pros::MotorBrake::hold);
      claw_motion_active = false;
      cascade_hold_active = false;
      claw_motor.brake();
      lift.brake();
      four_bar.brake();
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
      claw_open = !claw_open;
      claw_motor.move_velocity(claw_open ? -200 : 200);
      claw_move_started = pros::millis();
      claw_motion_active = true;
      claw_stall_detection = true;
      claw_stall_timer_active = false;
    }

    if (controller_1.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)){
      claw_motor.move(10);
      claw_move_started = pros::millis();
      claw_motion_active = true;
      claw_stall_detection = false;
    }

    if (controller_1.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)){
      claw_motor.move(-10);
      claw_move_started = pros::millis();
      claw_motion_active = true;
      claw_stall_detection = false;
    }

    bool raise_four_bar = controller_1.get_digital(pros::E_CONTROLLER_DIGITAL_L2);
    bool lower_four_bar = controller_1.get_digital(pros::E_CONTROLLER_DIGITAL_UP);

    static int lift_speed = 0;
    static int lift_x = 0;

    if (raise_four_bar != lower_four_bar) {
      four_bar.move_voltage(raise_four_bar ? 12000 : -12000);
    } else {
      // four_bar.set_brake_mode(pros::MotorBrake::coast);
      four_bar.brake();
    }

    if (controller_1.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
      cascade_hold_active = false;
      lift.move_voltage(12000);
    } else if (controller_1.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
      cascade_hold_active = false;
      lift.move_voltage(-12000);
    } else if (!cascade_hold_active) {
      lift.move_voltage(0);
    }

    if (claw_motion_active) {
      std::uint32_t now = pros::millis();
      std::uint32_t elapsed = now - claw_move_started;
      bool stalled = false;
      if (claw_stall_detection && elapsed >= claw_startup_ms) {
        if (std::abs(claw_motor.get_actual_velocity()) <= claw_stall_velocity_rpm) {
          if (!claw_stall_timer_active) {
            claw_stall_started = now;
            claw_stall_timer_active = true;
          } else if (now - claw_stall_started >= claw_stall_ms) {
            stalled = true;
          }
        } else {
          claw_stall_timer_active = false;
        }
      }
      if (stalled || elapsed >= claw_timeout_ms) {
        claw_motor.brake();
        claw_motion_active = false;
        claw_stall_timer_active = false;
        if (stalled && claw_stall_detection && !claw_open) {
          lift.set_brake_mode_all(pros::MotorBrake::hold);
          lift.move_absolute(lift.get_position() + 10, 100);
          cascade_hold_active = true;
        }
      }
    }

    pros::delay(10);
  }
}

void runPreAutonomous() {
  // Calibrate the inertial sensor and wait for it (about 2 seconds)
  inertial_sensor.reset(true);
  claw_motor.set_brake_mode(pros::MotorBrake::hold);
  lift.set_brake_mode_all(pros::MotorBrake::hold);

  // X-drive or mecanum: useHolonomicDrive(left_front, right_front, left_back, right_back);
  // H-drive: useHDrive(strafe_motor);   (see the docs: Guide > Drive Types)

  // odom tracking (picks the setup from using_horizontal_tracker / using_vertical_tracker)
  startOdometry();

  // Optional: MCL uses the distance sensors to keep odometry from drifting while driving.
  // Needs field-centered coordinates, so start each auton with setPose() at the real field position.
  startMcl();

  // Autonomous routines for the selector, in the order they appear on the Brain screen
  addAuton("Left Auton", leftAuton);
  addAuton("Right Auton",rightAuton);
  //addAuton("Tuning Test", exampleAuton);
  //addAuton("Move 24 Inches", move24);
  //addAuton("Turn 90 Degrees", turn90);
  //addAuton("RW Skills Copy", translatedSkillsAuton);
  //addAuton("Drive Calibration", calibrateDrive);  // For the simulator (see the docs: Simulator > Calibrating)
  startAutonSelector();
}
