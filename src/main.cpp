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
  mClaw.setStopping(hold);
  gWinch.setStopping(hold);
  sInertial.startCalibration();
  gLeft.setStopping(brake);
  gRight.setStopping(brake);
  // All activities that occur before the competition starts
  // Example: clearing encoders, setting servo positions, ...
}

/*---------------------------------------------------------------------------*/
/*                                   PID                                     */
/* This sets up the PID function for the robot during the autonomous period  */
/*---------------------------------------------------------------------------*/

void drivePID(double targetInches, double kP = 0.11, double kI = 0, double kD = 0.025) {

  double targetDegrees = inchesToDegrees(targetInches);

  // Resets the sensors positions to zero
  sOdomFB.resetPosition();

  double error = targetDegrees;
  double integral = 0;
  double derivative = 0;
  double lastError = targetDegrees;
  double maxIntegral = 100;

  while (fabs(error) > 1.0) { //Keep running until you’re within 1° of your target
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
  
    // Power output
    if (power > 100) power = 100;
    if (power < -100) power = -100;

    // The velocity that the drivetrain is set to over time
    gLeft.spin(forward, power, percent);
    gRight.spin(forward, power, percent);

    // Small loop delay
    wait(20, msec);
  }

  gLeft.stop();
  gRight.stop();
}

void turnPID(double targetAngle, double kP = 0.1, double kI = 0.1, double kD = 0.1) {

  sInertial.resetRotation();

  double err = targetAngle;
  double integ = 0;
  double deriv = 0;
  double last = 0;
  const double maxI = 50.0;

  while (fabs(err) > 1.0) {
    err = targetAngle - fabs(sInertial.rotation(degrees));
    integ += err;
    if (integ >  maxI) integ =  maxI;
    if (integ < -maxI) integ = -maxI;
    deriv = err - last;
    last  = err;

    double power = kP*err + kI*integ + kD*deriv;
    if (power > 100) power = 100;
    if (power < -100) power = -100;

    gLeft.spin(forward,power, percent);
    gRight.spin(reverse,power, percent);

    wait(20, msec);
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
drivePID(24);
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
// Velocity Percents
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
