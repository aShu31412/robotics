#include "vex.h"

using namespace vex;
using signature = vision::signature;
using code = vision::code;

brain Brain;

controller Controller1 = controller(primary);

motor LeftMotorMotorA = motor(PORT1, ratio18_1, false);
motor LeftMotorMotorB = motor(PORT2, ratio18_1, false);
motor_group LeftMotor = motor_group(LeftMotorMotorA, LeftMotorMotorB);

motor RightMotorMotorA = motor(PORT3, ratio18_1, true);
motor RightMotorMotorB = motor(PORT4, ratio18_1, true);
motor_group RightMotor = motor_group(RightMotorMotorA, RightMotorMotorB);

motor liftMotorLeft = motor(PORT1, ratio36_1, false);
motor liftMotorRight = motor(PORT2, ratio36_1, true);
motor_group LiftGroup = motor_group(liftMotorLeft, liftMotorRight);

pneumatics Claw = pneumatics(Brain.ThreeWirePort.A);

inertial InertialSensor(PORT10);
rotation RotationSensor(PORT5);

bool RemoteControlCodeEnabled = true;

void vexcodeInit(void) {
  // nothing to initialize
}