/*----------------------------------------------------------------------------*/
/*                                                                            */
/*    Module:       main.cpp                                                  */
/*    Author:       Darren Gola                                               */
/*    Created:      10/16/2026, 4:51:31 PM                                    */
/*    Description:  V5 project                                                */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "PID.h"

using namespace vex;

// A global instance of competition
competition Competition;

// define your global instances of motors and other devices here
brain Brain;
controller Controller;
// Drivetrain
motor mFrontL = motor(PORT4,ratio6_1,false);
motor mBackL = motor(PORT1, ratio6_1, true);
motor mFrontR = motor(PORT7, ratio6_1, true);
motor mBackR = motor(PORT10, ratio6_1, false);
motor_group gLeft = motor_group(mFrontL,mBackL);
motor_group gRight = motor_group(mFrontR,mBackR);
// Rachet
motor mClaw = motor(PORT19, ratio18_1, true);
// Lift
motor mWinchFL = motor(PORT2, ratio18_1, false);
motor mWinchFR = motor(PORT9, ratio18_1, true);
motor mWinchBL = motor(PORT3, ratio18_1, true);
motor mWinchBR = motor(PORT8, ratio18_1, false);
motor_group gWinch = motor_group(mWinchFL,mWinchFR,mWinchBL,mWinchBR);
// Sensors
inertial sInertial = inertial(PORT6);
rotation sOdomFB = rotation(PORT20);
rotation sOdomLR = rotation(PORT11);

/*---------------------------------------------------------------------------*/
/*                          Pre-Autonomous Functions                         */
/*                                                                           */
/*  You may want to perform some actions before the competition starts.      */
/*  Do them in the following function.  You must return from this function   */
/*  or the autonomous and usercontrol tasks will not be started.  This       */
/*  function is only called once after the V5 has been powered on and        */
/*  not every time that the robot is disabled.                               */
/*---------------------------------------------------------------------------*/
// Turns motor rotations into inches
double inchesToDegrees(double inches) {
  return ((inches/(M_PI*2))*360);
}

void pre_auton(void) {
  // Stopping Presets
  mClaw.setStopping(hold);
  gWinch.setStopping(hold);
  gLeft.setStopping(coast);
  gRight.setStopping(coast);
  // Calibration
  sInertial.startCalibration();
  // Velocity Percents
  mWinchFL.setVelocity(100, percent);
  mWinchFR.setVelocity(100, percent);
  mWinchBL.setVelocity(100, percent);
  mWinchBR.setVelocity(100, percent);
  mClaw.setVelocity(100, percent);
  // All activities that occur before the competition starts
  // Example: clearing encoders, setting servo positions, ...
}

/*---------------------------------------------------------------------------*/
/*                                   PID                                     */
/* This sets up the PID function for the robot during the autonomous period  */
/*---------------------------------------------------------------------------*/

void drivePID(double targetInches, double kP = 0.115, double kI = 0, double kD = 0.24, double capSpeed = 80) {

  double targetDegrees = inchesToDegrees(targetInches);

  // Resets the sensors positions to zero
  sOdomFB.resetPosition();

  double error = targetDegrees;
  double integral = 0;
  double derivative = 0;
  double lastError = error;
  double maxIntegral = 100;

  while (fabs(error) > 6.0) { //Keep running until you’re within 1° of your target
    double avgPos = sOdomFB.position(degrees);

    error = targetDegrees - avgPos;
    integral += error; // Updates the integral term based off past error by adding integral and error together

    // Anti-windup
    // Large accumulation of error over time
    if (integral > maxIntegral) integral = maxIntegral;
    if (integral < -maxIntegral) integral = -maxIntegral;

    derivative = error - lastError;
    lastError = error;

    double power = (kP * error) + (kI * integral) + (kD * derivative);

    // Power limits
    if (power > capSpeed) power = capSpeed;
    if (power < -capSpeed) power = -capSpeed;

    // The velocity that the drivetrain is set to over time
    gLeft.spin(forward, power, percent);
    gRight.spin(forward, power, percent);

    // Small loop delay
    wait(10, msec);
  }

  gLeft.stop(coast);
  gRight.stop(coast);
}

void turnPID(double targetAngle, double kP = 0.45, double kI = 0.05, double kD = 0.075, double speedCap = 50) {

  sInertial.resetRotation();

  double err = targetAngle;
  double integ = 0;
  double deriv = 0;
  double last = 0;
  const double maxI = 100.0;

  while (fabs(err) > 4.0) {
    err = targetAngle - sInertial.heading(degrees);
    integ += err;
    if (integ >  maxI) integ =  maxI;
    if (integ < -maxI) integ = -maxI;
    deriv = err - last;
    last  = err;
    
    Brain.Screen.setCursor(1, 1);
    Brain.Screen.clearLine(1);
    Brain.Screen.print("Heading: %.2f", sInertial.heading(degrees));

    Brain.Screen.setCursor(2, 1);
    Brain.Screen.clearLine(2);
    Brain.Screen.print("Rotation: %.2f", sInertial.rotation(degrees));

    double power = kP*err + kI*integ + kD*deriv;
    if (power > speedCap) power = speedCap;
    if (power < -speedCap) power = -speedCap;

    gLeft.spin(forward,power, percent);
    gRight.spin(reverse,power, percent);

    wait(10, msec);
  }

  gLeft.stop();
  gRight.stop();

}
/*---------------------------------------------------------------------------*/
/*                                                                           */
/*                              Autonomous Task                              */
/*                                                                           */
/*  This task is used to control your robot during the autonomous phase of   */
/*  a VEX Competition.                                                       */
/*                                                                           */
/*  You must modify the code to add your own robot specific commands here.   */
/*---------------------------------------------------------------------------*/

void autonomous(void) {
sInertial.resetHeading();
mClaw.spin(forward);
drivePID(14);
//turn to goal
turnPID(90);
gWinch.spinFor(180, degrees, false);
drivePID(20.5, 0.115, 0, 0.24, 50);
gWinch.spinFor(-30, degrees, true);
mClaw.spin(reverse);
// score
wait(0.2, sec);
mClaw.stop();
drivePID(-29);
gWinch.spinFor(-150, degrees, false);
turnPID(180);
mClaw.spin(forward);
drivePID(15, 0.115, 0, 0.24, 50);
// matchload
wait(0.2, sec);
drivePID(-15);
turnPID(90);
gWinch.spinFor(290, degrees, false);
drivePID(28.5, 0.115, 0, 0.24, 50);
gWinch.spinFor(-30, degrees, true);
mClaw.spin(reverse);
// score
wait(0.2, sec);
mClaw.stop();
drivePID(-29);
gWinch.spinFor(-260, degrees, false);
turnPID(180);
mClaw.spin(forward);
drivePID(15, 0.115, 0, 0.24, 50);
wait(0.2, sec);

// drivePID(24, 0.115, 0, 0.24, 25);

}

/*---------------------------------------------------------------------------*/
/*                                                                           */
/*                              User Control Task                            */
/*                                                                           */
/*  This task is used to control your robot during the user control phase of */
/*  a VEX Competition.                                                       */
/*                                                                           */
/*  You must modify the code to add your own robot specific commands here.   */
/*---------------------------------------------------------------------------*/

void usercontrol() {
mWinchFL.setVelocity(100, percent);
mWinchFR.setVelocity(100, percent);
mWinchBL.setVelocity(100, percent);
mWinchBR.setVelocity(100, percent);
mClaw.setVelocity(100, percent);
  while (1) {
    // Drivetrain
    gLeft.setVelocity(Controller.Axis3.position()+Controller.Axis1.position(), percent);
    gRight.setVelocity(Controller.Axis3.position()-Controller.Axis1.position(), percent);
    gRight.spin(forward);
    gLeft.spin(forward);
    // Rachet
    if(Controller.ButtonR1.pressing()) {
      mClaw.spin(forward);
    } else if (Controller.ButtonR2.pressing()) {
      mClaw.spin(reverse);
    }  else{
      mClaw.stop();
    }
    // Winch
    if(Controller.ButtonL1.pressing()) {
      gWinch.spin(forward);
    } else if (Controller.ButtonL2.pressing()) {
      gWinch.spin(reverse);
    }  else{
      gWinch.stop();
    }
    
    wait(20, msec); // Sleep the task for a short amount of time to
                    // prevent wasted resources.
  }
}

//
// Main will set up the competition functions and callbacks.
//
int main() {
  // Set up callbacks for autonomous and driver control periods.
  Competition.autonomous(autonomous);
  Competition.drivercontrol(usercontrol);

  // Run the pre-autonomous function.
  pre_auton();

  // Prevent main from exiting with an infinite loop.
  while (true) {
    wait(100, msec);
  }
}
