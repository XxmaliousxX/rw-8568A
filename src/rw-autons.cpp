#include "rw-config.h"

// IMPORTANT: Remember to add respective function declarations to include/rw-config.h
// Then add each routine to the auton selector with addAuton() in runPreAutonomous() (src/rw-user.cpp)
// Format: returnType functionName() { code }

void leftAuton() {
  setPose(-56, -60, 0);
  resetPositionLeft();
  resetPositionBack();
  claw_motor.move_absolute(30, 100);
  claw_motor.brake();
  lift.move_absolute(500, 200);
  pros::delay(300);
  moveToPoint(-28, -47, 1, 1600, true, 7);

runAsync([]() { lift.move_absolute(0, 200); });
  claw_motor.move_absolute(-90, 100);
  pros::delay(400);
  lift.move_absolute(0, 120);
  moveToPoint(-55.5, -47, -1, 1000, true, 7.5);
  turnToAngle(180, 1500);
  //claw_motor.move_absolute(-30,200);
  resetPositionRight();
  resetPositionFront();
  moveToPoint(-58,-62.5,1,1000,true,7);
 // driveTo(10.5, 1000, true, 8);
  pros::delay(200);
  claw_motor.move_absolute(30, 200);
  driveTo(-6, 700, true);
  driveTo(5, 600, true);
  driveTo(-10, 800, true, 8);
  lift.move_absolute(200, 200);
  pros::delay(200);
  runAsync([]() { lift.move_absolute(1100, 200); });
  moveToPoint(-28, -46, 1, 1600, true, 7);
  lift.move_absolute(800, 200);
  pros::delay(400);


  claw_motor.move_absolute(-90, 100);
  pros::delay(400);
  lift.move_absolute(0, 120);

  moveToPoint(-55.5, -47, -1, 1000, true, 7);
  turnToAngle(180, 1500);
  //claw_motor.move_absolute(-30,200);
  resetPositionRight();
  resetPositionFront();
 // driveTo(12.5, 1000, true, 8);
  moveToPoint(-58.5,-62.5,1,1000,true,7);
  pros::delay(200);
  claw_motor.move_absolute(30, 200);
  runAsync([]() { lift.move_absolute(0, 200); });
  driveTo(-11, 800, true, 8);
  lift.move_absolute(200, 200);
  pros::delay(200);
  runAsync([]() { lift.move_absolute(1700, 200); });
  moveToPoint(-28, -46, 1, 1600, true, 6.5);
  pros::delay(200);
  lift.move_absolute(1300, 200);
  pros::delay(400);


  claw_motor.move_absolute(-90, 100);
  lift.brake();
  pros::delay(400);
  /*lift.move_absolute(0, 120);
   moveToPoint(-55.5, -47, -1, 1000, true, 5);
  turnToAngle(180, 1500);
  claw_motor.move_absolute(-30,200);
  resetPositionRight();
  resetPositionFront();
 // driveTo(12.5, 1000, true, 8);
  moveToPoint(-58,-62.5,1,1000,true,5);
  pros::delay(200);
  claw_motor.move_absolute(30, 200);

  driveTo(-10, 800, true, 8);
  lift.move_absolute(200, 200);
  pros::delay(200);
  runAsync([]() { four_bar.move_absolute(3000, 200); });
  moveToPoint(-28, -48, 1, 1600, true, 7);

  claw_motor.move_absolute(-90, 100);

  
*/
}

void rightAuton() {
  setPose(56, -60, 0);
  resetPositionRight();
  resetPositionBack();
  claw_motor.move_absolute(30, 100);
  claw_motor.brake();
  lift.move_absolute(560, 200);
  pros::delay(300);
  moveToPoint(28, -47, 1, 1600, true, 7);

runAsync([]() { lift.move_absolute(10, 200); });
  claw_motor.move_absolute(-90, 100);
  pros::delay(400);
  lift.move_absolute(0, 120);
  moveToPoint(55.5, -47, -1, 1000, true, 7.5);
  turnToAngle(180, 1500);
  //claw_motor.move_absolute(-30,200);
  resetPositionLeft();
  resetPositionFront();
  moveToPoint(58,-62.5,1,1000,true,7);
 // driveTo(10.5, 1000, true, 8);
  pros::delay(200);
  claw_motor.move_absolute(30, 200);
  driveTo(-6, 700, true);
  driveTo(5, 600, true);
  driveTo(-10, 800, true, 8);
  lift.move_absolute(200, 200);
  pros::delay(200);
  runAsync([]() { lift.move_absolute(1100, 200); });
  moveToPoint(28, -46, 1, 1600, true, 7);
  lift.move_absolute(800, 200);
  pros::delay(400);


  claw_motor.move_absolute(-90, 100);
  pros::delay(400);
  lift.move_absolute(0, 120);

  moveToPoint(55.5, -47, -1, 1000, true, 7);
  turnToAngle(180, 1500);
  //claw_motor.move_absolute(-30,200);
  resetPositionLeft();
  resetPositionFront();
 // driveTo(12.5, 1000, true, 8);
  moveToPoint(58,-62.5,1,1000,true,7);
  pros::delay(200);
  claw_motor.move_absolute(30, 200);
  runAsync([]() { lift.move_absolute(30, 200); });
  driveTo(-10, 800, true, 8);
  lift.move_absolute(200, 200);
  pros::delay(200);
  runAsync([]() { lift.move_absolute(1700, 200); });
  moveToPoint(28, -46, 1, 1600, true, 6.5);
  pros::delay(200);
  lift.move_absolute(1300, 200);
  pros::delay(400);


  claw_motor.move_absolute(-90, 100);
  lift.brake();
  pros::delay(400);
  /*lift.move_absolute(0, 120);
   moveToPoint(-55.5, -47, -1, 1000, true, 5);
  turnToAngle(180, 1500);
  claw_motor.move_absolute(-30,200);
  resetPositionRight();
  resetPositionFront();
 // driveTo(12.5, 1000, true, 8);
  moveToPoint(-58,-62.5,1,1000,true,5);
  pros::delay(200);
  claw_motor.move_absolute(30, 200);

  driveTo(-10, 800, true, 8);
  lift.move_absolute(200, 200);
  pros::delay(200);
  runAsync([]() { four_bar.move_absolute(3000, 200); });
  moveToPoint(-28, -48, 1, 1600, true, 7);

  claw_motor.move_absolute(-90, 100);

  
*/
}

void exampleAuton() {
  // Use this for tuning linear and turn pid
  driveTo(60, 3000);
  turnToAngle(90, 2000);
  turnToAngle(135, 2000);
  turnToAngle(150, 2000);
  turnToAngle(160,2000);
  turnToAngle(165, 2000);
  turnToAngle(0, 2000);
  driveTo(-60, 3000);
}

void move24(){
  setPose(0, 0, 0);
  driveTo(24, 3000);  
}

void turn90(){
  setPose(0, 0, 0);
  turnToAngle(90, 2000);
}

void translatedSkillsAuton() {
  // LemLib's local (0, 0) start corresponds to (-56, -60) on the field.
  setPose(-56, -60, 0);
  resetPositionLeft();
  resetPositionBack();

  // Approximate moveToPose with boomerang. RW has no per-motion minSpeed option,
  // and dlead is not directly equivalent to LemLib's path shaping.
  boomerang(-31, -48, 1, 90, 0.3, 1000, false);
  // LemLib maxSpeed=50 is approximately 4.7 V on RW's 12 V output scale.
  moveToPoint(-29.5, -51, 1, 600, false, 12.0 * 50.0 / 127.0);

  moveToPoint(-63, -49, -1, 1000);
  turnToAngle(180, 1000);
  moveToPoint(-63, -68, 1, 1000, false, 12.0 * 50.0 / 127.0);
  moveToPoint(-62, -55, 1, 1000);
  boomerang(-31, -51, 1, 90, 0.3, 3000);

  moveToPoint(-64, -49, -1, 1000);
  turnToAngle(183, 1000);
  moveToPoint(-63.4, -68, 1, 1000, false, 12.0 * 50.0 / 127.0);
  moveToPoint(-62, -55, 1, 1000);
  boomerang(-31, -51.3, 1, 90, 0.3, 3000);

  moveToPoint(-63, -49, -1, 1000);
  turnToAngle(183, 1000);
  moveToPoint(-63.7, -68, 1, 1000, false, 12.0 * 50.0 / 127.0);
  moveToPoint(-62, -55, 1, 1000);
  boomerang(-31, -51, 1, 90, 0.3, 3000);
}



/*
 * asyncExample
 * Shows background motions: start a move, run the intake while it drives, and stop it early with a sensor.
 
void asyncExample() {
  setPose(0, 0, 0);

  // Start driving in the background, then start the intake 12 inches into the move
  runAsync([]{ moveToPoint(0, 48, 1, 3000); });
  waitUntilTraveled(12);
  intake_motor.move_voltage(12000);

  // Stop the move early once the intake sensor sees an object
  while (isMotionRunning() && intake_distance.get() >= 50) {
    pros::delay(5);
  }
  cancelMotion();
  waitForMotion();
  intake_motor.brake();

  // Turn around and drive back
  runAsync([]{
    turnToAngle(180, 1500);
    moveToPoint(0, 0, 1, 3000);
  });
  waitForMotion();
}
*/
/*
 * pathExample
 * Drives a smooth S-curve with pure pursuit, then backs along it with RAMSETE.
 * Paths use field coordinates, so the auton starts with setPose().
 
void pathExample() {
  setPose(-36, -60, 0);
  Path out = pathFromPoints({{-36, -60}, {-36, -32}, {-12, -22}, {12, -30}, {34, -24}});
  followPath(out, 5000);
  Path back = pathFromPoints({{34, -24}, {12, -30}, {-12, -22}, {-36, -32}, {-36, -52}});
  followPathRamsete(back, 5000, true);
}
*/

/*
 * profiledExample
 * Straight drives and turns with motion profiles: they speed up and slow down smoothly.
 
void profiledExample() {
  driveProfiled(36, 3000);
  turnProfiled(90, 2000);
  driveProfiled(24, 3000);
  turnProfiled(0, 2000);
  driveProfiled(-36, 3000);
}
*/