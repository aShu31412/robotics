#include "vex.h"

using namespace vex;

competition Competition;

const double WHEEL_DIAMETER_CM = 3.25 * 2.54;
const double WHEEL_CIRCUMFERENCE_CM = WHEEL_DIAMETER_CM * 3.14159;
const double GEAR_RATIO = 60.0 / 36.0;





void pre_auton(void) {
  LiftGroup.spin(directionType::rev, 100, velocityUnits::pct);
  wait(500, msec);
  LiftGroup.stop();
  LiftGroup.resetPosition();
}



void autonomous(void) {
  auto driveAuton = [](double maxVoltage, double distance_cm, double turn_angle_deg) {
    RotationSensor.resetPosition();
    InertialSensor.resetRotation();
    wait(200, msec);

    double targetRotations = (distance_cm / WHEEL_CIRCUMFERENCE_CM) * GEAR_RATIO;
    double targetDegrees = targetRotations * 360.0;

    double kP_drive = 0.35;
    double kD_drive = 0.05;
    double kP_turn = 0.8;
    double kD_turn = 0.15;

    double driveIntegral = 0;
    double lastDriveError = 0;
    double turnIntegral = 0;
    double lastTurnError = 0;

    bool driveDone = false;
    bool turnDone = false;

    if (fabs(distance_cm) < 1.0) driveDone = true;
    if (fabs(turn_angle_deg) < 1.0) turnDone = true;

    while (!(driveDone && turnDone)) {
      double currentRotations = RotationSensor.position(rotationUnits::deg) / 360.0;
      double currentDegrees = InertialSensor.rotation(rotationUnits::deg);

      double driveError = targetDegrees - (currentRotations * 360.0);
      double turnError = turn_angle_deg - currentDegrees;

      driveIntegral += driveError;
      turnIntegral += turnError;

      double driveDerivative = driveError - lastDriveError;
      double turnDerivative = turnError - lastTurnError;

      lastDriveError = driveError;
      lastTurnError = turnError;

      double driveOutput = (driveError * kP_drive) + (driveIntegral * 0.0) + (driveDerivative * kD_drive);
      double turnOutput = (turnError * kP_turn) + (turnIntegral * 0.0) + (turnDerivative * kD_turn);

      if (driveOutput > maxVoltage) driveOutput = maxVoltage;
      if (driveOutput < -maxVoltage) driveOutput = -maxVoltage;
      if (turnOutput > maxVoltage) turnOutput = maxVoltage;
      if (turnOutput < -maxVoltage) turnOutput = -maxVoltage;

      if (fabs(driveError) < 15.0) driveDone = true;
      if (fabs(turnError) < 2.0) turnDone = true;

      if (driveDone) driveOutput = 0;
      if (turnDone) turnOutput = 0;

      double leftPower = driveOutput + turnOutput;
      double rightPower = driveOutput - turnOutput;

      LeftMotor.spin(directionType::fwd, leftPower, voltageUnits::volt);
      RightMotor.spin(directionType::fwd, rightPower, voltageUnits::volt);

      wait(20, msec);
    }

    LeftMotor.stop();
    RightMotor.stop();
  };

  auto liftTo = [](double targetDeg, double maxVoltage = 12.0) {
    const double kP = 0.35;
    const double kD = 0.05;
    const double MAX_HEIGHT = 1680.0;
    const double TIP_HEIGHT = 1120.0;
    const double MIN_POWER_AT_TIP = 4.0;

    LiftGroup.resetPosition();
    double lastError = 0;

    while (true) {
      double currentPos = LiftGroup.position(rotationUnits::deg);
      double error = targetDeg - currentPos;
      double derivative = error - lastError;
      lastError = error;

      double power = (error * kP) + (derivative * kD);

      double powerLimit = maxVoltage;
      if (currentPos > TIP_HEIGHT) {
        double t = (currentPos - TIP_HEIGHT) / (MAX_HEIGHT - TIP_HEIGHT);
        if (t > 1.0) t = 1.0;
        powerLimit = maxVoltage - (maxVoltage - MIN_POWER_AT_TIP) * t;
      }

      if (power > powerLimit) power = powerLimit;
      if (power < -powerLimit) power = -powerLimit;

      LiftGroup.spin(directionType::fwd, power, voltageUnits::volt);

      if (fabs(error) < 10.0) break;
      wait(20, msec);
    }
    LiftGroup.stop();
  };

  auto clawSet = [](bool open) {
    if (open) Claw.open();
    else Claw.close();
  };

  driveAuton(10, 50, 0);
  liftTo(800, 10);
  clawSet(true);
  wait(300, msec);
  clawSet(false);
  wait(300, msec);
  liftTo(0);
  wait(500, msec);
  driveAuton(10, 0, 90);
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