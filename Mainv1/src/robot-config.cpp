#include "vex.h"

using namespace vex;
using signature = vision::signature;
using code = vision::code;

// A global instance of brain used for printing to the V5 Brain screen
brain  Brain;

// VEXcode device constructors
controller Controller1 = controller(primary);
motor LeftMotorMotorA = motor(PORT1, ratio18_1, false);
motor LeftMotorMotorB = motor(PORT2, ratio18_1, false);
motor_group LeftMotor = motor_group(LeftMotorMotorA, LeftMotorMotorB);
motor RightMotorMotorA = motor(PORT3, ratio18_1, true);
motor RightMotorMotorB = motor(PORT4, ratio18_1, true);
motor_group RightMotor = motor_group(RightMotorMotorA, RightMotorMotorB);
//motor Intake = motor(PORT5, ratio18_1, false);
//motor Lift = motor(PORT6, ratio18_1, false);
//motor Claw = motor(PORT7, ratio18_1, false);
//motor ClawSpin = motor(PORT8, ratio18_1, false);


// VEXcode generated functions
// define variable for remote controller enable/disable
bool RemoteControlCodeEnabled = true;

/**
 * Used to initialize code/tasks/devices added using tools in VEXcode Pro.
 * 
 * This should be called at the start of your int main function.
 */
void vexcodeInit( void ) {
  // nothing to initialize
}