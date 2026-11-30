#include "vex.h"

using namespace vex;

competition Competition;

void pre_auton(void) {
  LiftGroup.spin(directionType::rev, 100, velocityUnits::pct);
  wait(1500, msec);
  LiftGroup.stop();
  LiftGroup.resetPosition();
}









void autonomous(void) {
}






void usercontrol(void) {
  class PID {
   public:
    double kP, kI, kD;
    double integral;
    double lastError;
    double maxIntegral;
    double maxOutput;

    PID(double p, double i, double d)
        : kP(p), kI(i), kD(d), integral(0.0), lastError(0.0),
          maxIntegral(100.0), maxOutput(100.0) {}

    void reset() {
      integral = 0.0;
      lastError = 0.0;
    }

    double update(double error) {
      integral += error;
      if (integral > maxIntegral) integral = maxIntegral;
      if (integral < -maxIntegral) integral = -maxIntegral;

      double derivative = error - lastError;
      lastError = error;

      double output = (error * kP) + (integral * kI) + (derivative * kD);
      if (output > maxOutput) output = maxOutput;
      if (output < -maxOutput) output = -maxOutput;
      return output;
    }
  };

  PID drivePID(0.35, 0.0, 0.05);

  double kP = 0.35;
  double kD = 0.05;
  double liftTarget = 0.0;
  double lastError = 0.0;
  const double MAX_HEIGHT = 1680.0;
  const double TIP_HEIGHT = 1120.0;
  const double MIN_POWER_AT_TIP = 40.0;

  bool clawOpen = false;
  bool clawButtonHeld = false;

  LiftGroup.resetPosition();
  liftTarget = LiftGroup.position(rotationUnits::deg);

  while (1) {
    int forward = Controller1.Axis3.position();
    int turn = Controller1.Axis4.position();

    int leftPower = forward + turn;
    int rightPower = forward - turn;

    double leftPos = LeftMotor.position(rotationUnits::deg);
    double rightPos = RightMotor.position(rotationUnits::deg);
    double driveError = leftPos - rightPos;
    double correction = drivePID.update(driveError);

    leftPower -= correction;
    rightPower += correction;

    if (leftPower > 100) leftPower = 100;
    if (leftPower < -100) leftPower = -100;
    if (rightPower > 100) rightPower = 100;
    if (rightPower < -100) rightPower = -100;

    LeftMotor.spin(vex::directionType::fwd, leftPower, percent);
    RightMotor.spin(vex::directionType::fwd, rightPower, percent);

    if (Controller1.ButtonL1.pressing()) {
      if (!clawButtonHeld) {
        clawOpen = !clawOpen;
        clawButtonHeld = true;
        if (clawOpen) {
          Claw.open();
        } else {
          Claw.close();
        }
      }
    } else {
      clawButtonHeld = false;
    }

    if (Controller1.ButtonR1.pressing()) {
      liftTarget += 15.0;
      if (liftTarget > MAX_HEIGHT) liftTarget = MAX_HEIGHT;
    } else if (Controller1.ButtonR2.pressing()) {
      liftTarget -= 15.0;
      if (liftTarget < 10.0) liftTarget = 10.0;
    }

    double currentPos = LiftGroup.position(rotationUnits::deg);
    double error = liftTarget - currentPos;
    double derivative = error - lastError;
    lastError = error;

    double power = (error * kP) + (derivative * kD);

    double powerLimit = 100.0;
    if (currentPos > TIP_HEIGHT) {
      double t = (currentPos - TIP_HEIGHT) / (MAX_HEIGHT - TIP_HEIGHT);
      if (t > 1.0) t = 1.0;
      powerLimit = 100.0 - (100.0 - MIN_POWER_AT_TIP) * t;
    }

    if (power > powerLimit) power = powerLimit;
    if (power < -powerLimit) power = -powerLimit;

    LiftGroup.spin(directionType::fwd, power, velocityUnits::pct);

    wait(20, msec);
  }
}









int main() {
  Competition.autonomous(autonomous);
  Competition.drivercontrol(usercontrol);

  pre_auton();

  while (true) {
    wait(100, msec);
  }
}