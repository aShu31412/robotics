#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "v5.h"
#include "v5_vcs.h"


#define waitUntil(condition)                                                   \
  do {                                                                         \
    wait(5, msec);                                                             \
  } while (!(condition))

#define repeat(iterations)                                                     \
  for (int iterator = 0; iterator < iterations; iterator++)


using namespace vex;

extern brain Brain;

// VEXcode devices
extern brain Brain;
extern controller Controller1;
extern motor leftBackMotor = motor(PORT1, ratio18_1, false);
extern motor leftFrontMotor = motor(PORT2, ratio18_1, false);
extern motor RightFrontMotor = motor(PORT3, ratio18_1, true);
extern motor RightBackMotor = motor(PORT4, ratio18_1, true);
extern motor_group LeftMotor(leftFrontMotor, leftBackMotor);
extern motor_group RightMotor(RightFrontMotor, RightBackMotor);
extern motor liftMotorLeft = motor(PORT5, ratio36_1, false);
extern motor liftMotorRight = motor(PORT6, ratio36_1, true);
extern motor_group LiftGroup(liftMotorLeft, liftMotorRight);
extern pneumatics Claw = pneumatics(Brain.ThreeWirePort.A);
extern inertial InertialSensor = inertial(Brain.ThreeWirePort.B);
extern rotation RotationSensor = rotation(Brain.ThreeWirePort.C);

/**
 * Used to initialize code/tasks/devices added using tools in VEXcode Pro.
 * 
 * This should be called at the start of your int main function.
 */
void vexcodeInit( void );