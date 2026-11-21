/*----------------------------------------------------------------------------*/
/*                                                                            */
/*    Module:       main.cpp                                                  */
/*    Author:       Darren Gola                                               */
/*    Created:      10/16/2026, 4:51:31 PM                                    */
/*    Description:  V5 project                                                */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"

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
motor mClaw = motor(PORT5, ratio18_1, true);
// Lift
motor mWinchFL = motor(PORT2, ratio18_1, false);
motor mWinchFR = motor(PORT9, ratio18_1, true);
motor mWinchBL = motor(PORT3, ratio18_1, true);
motor mWinchBR = motor(PORT8, ratio18_1, false);
motor_group gWinch = motor_group(mWinchFL,mWinchFR,mWinchBL,mWinchBR);
// Sensors
inertial sInertial = inertial(PORT6);
rotation sOdomFR = rotation(PORT20);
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
float incalc(float a) {
  float spinny = a/6.48;
  return spinny;
}

void pre_auton(void) {
  mClaw.setStopping(hold);
  gWinch.setStopping(hold);
  // sInertial.startCalibration();

  // All activities that occur before the competition starts
  // Example: clearing encoders, setting servo positions, ...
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
// 90 deg turn = 12in
void autonomous(void) {
  // Resets the motor position to 0 to ensure correct values
  gLeft.resetPosition();
  gRight.resetPosition();
  // sInertial.resetHeading();
  // Sets the drivetrain velocity to 50 percent for better accuracy
  gLeft.setVelocity(50, percent);
  gRight.setVelocity(50, percent);
  // Moves the bot forward 5in
  gLeft.spinTo(incalc(5), turns, false);
  gRight.spinTo(incalc(5), turns, true);
//  sInertial.setHeading(0, deg);
//  while(sInertial.heading(degrees) < 91 && sInertial.heading(degrees) > 89){
//    gLeft.spin(forward);
 //   gRight.spin(reverse);
 // } 
 // gLeft.stop();
 // gRight.stop();
  // Resets the motors again so values don't need to be added
  gLeft.resetPosition();
  gRight.resetPosition();
  // Rotates the bot 90 degrees to the right
  gRight.spinTo(incalc(-12), turns, false);
  gLeft.spinTo(incalc(12), turns, true);

  // ..........................................................................
  // Insert autonomous user code here.
  // ..........................................................................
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
  // User control code here, inside the loop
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
    if(Controller.ButtonL1.pressing()) {
      mClaw.spin(forward);
    } else if (Controller.ButtonL2.pressing()) {
      mClaw.spin(reverse);
    }  else{
      mClaw.stop();
    }
    // Winch
    if(Controller.ButtonR1.pressing()) {
      gWinch.spin(forward);
    } else if (Controller.ButtonR2.pressing()) {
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
