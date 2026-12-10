#include "vex.h"
#include "robot-config.h"

using namespace vex;
using signature = vision::signature;
using code = vision::code;

brain Brain;

controller Controller1 = controller(primary);

motor LeftMotorMotorA = motor(PORT11, ratio18_1, true);
motor LeftMotorMotorB = motor(PORT5, ratio18_1, true);
motor_group LeftMotor = motor_group(LeftMotorMotorA, LeftMotorMotorB);

motor RightMotorMotorA = motor(PORT12, ratio18_1, false);
motor RightMotorMotorB = motor(PORT8, ratio18_1, false);
motor_group RightMotor = motor_group(RightMotorMotorA, RightMotorMotorB);

motor liftMotorLeft = motor(PORT1, ratio36_1, false);
motor liftMotorRight = motor(PORT10, ratio36_1, true);
motor_group LiftGroup = motor_group(liftMotorLeft, liftMotorRight);

pneumatics Claw = pneumatics(Brain.ThreeWirePort.A);

inertial InertialSensor = inertial(PORT7, right);


bool RemoteControlCodeEnabled = true;

void vexcodeInit(void) {
  // nothing to initialize
}


