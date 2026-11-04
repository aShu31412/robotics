/*----------------------------------------------------------------------------*/
/*                                                                            */
/*    Module:       main.cpp                                                  */
/*    Author:       C:\Users\anshu_tbk5m6c                                    */
/*    Created:      Fri Oct 30 2026                                           */
/*    Description:  V5 project                                                */
/*                                                                            */
/*----------------------------------------------------------------------------*/

// ---- START VEXCODE CONFIGURED DEVICES ----
// Robot Configuration:
// [Name]               [Type]        [Port(s)]
// Controller1          controller                    
// LeftMotor            motor_group   1, 2            
// RightMotor           motor_group   3, 4            
// Intake               motor         5               
// Lift                 motor         6               
// Claw                 motor         7               
// ClawSpin             motor         8               
// ---- END VEXCODE CONFIGURED DEVICES ----

#include "vex.h"

using namespace vex;

int main() {
  // Initializing Robot Configuration. DO NOT REMOVE!
  vexcodeInit();

  while (true) {
        // Read Left Stick: Axis3 is vertical, Axis4 is horizontal
        int forward = Controller1.Axis3.position();
        int turn = Controller1.Axis4.position();
        
        // Combine forward and turn speeds
        int leftPower = forward + turn;
        int rightPower = forward - turn;
        
        // Spin the motors
        LeftMotor.spin(vex::directionType::fwd, leftPower, percent);
        RightMotor.spin(vex::directionType::fwd, rightPower, percent);
        
        wait(20, msec); // Prevent overloading the CPU




    int liftPower = Controller1.Axis2.position(); // Up/down on right stick
    
    // Check if the joystick is pushed past a small 10% deadband
    if (abs(liftPower) > 10) { 
        Lift.spin(directionType::fwd, liftPower, percent);
    } else {
        // 'hold' actively locks the heavy DR4B arm in place against gravity
        Lift.stop(brakeType::hold); 

    }
    
    // Small delay to keep the robot brain running smoothly
    wait(20, msec); 


    if (Controller1.ButtonR1.pressing()) {
    // Press R1 to close and grab
    Claw.spin(directionType::fwd, 100, percent);
} 
else if (Controller1.ButtonR2.pressing()) {
    // Press R2 to open and release
    Claw.spin(directionType::rev, 100, percent);
} 
else {
    // When you let go, 'hold' keeps the claw clamped tightly on the object
    Claw.stop(brakeType::hold); 
}

    }

  while (true) {

      if (Controller1.ButtonR1.pressing()) {

          Intake.spin(reverse);
          
      }

      else if (Controller1.ButtonR2.pressing()) {
          Intake.spin(forward);                         



}
      }
      
          }
  

