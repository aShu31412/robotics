#include "vex.h"
#include "robot-config.h"

using namespace vex;

competition Competition;

// ──────────────────────────────────────────────
// Robot Physical Constants
// ──────────────────────────────────────────────
const double WHEEL_DIAMETER_CM   = 3.25 * 2.54;
const double WHEEL_CIRCUMFERENCE = WHEEL_DIAMETER_CM * 3.14159265358979323846;
const double GEAR_RATIO          = 60.0 / 36.0;

const double LIFT_MAX_HEIGHT     = 1680.0;
const double LIFT_TIP_HEIGHT     = 1120.0;
const double LIFT_MIN_POWER_TIP  = 4.0;

const double TIP_PITCH_LIMIT     = 15.0;
const double TIP_ROLL_LIMIT      = 15.0;

double clamp(double v, double lo, double hi);

// ──────────────────────────────────────────────
// Pre-Auton
// ──────────────────────────────────────────────
void pre_auton(void) {
  LiftGroup.spin(directionType::rev, 100, velocityUnits::pct);
  wait(500, msec);
  LiftGroup.stop();
  LiftGroup.resetPosition();
}

// ──────────────────────────────────────────────
// PID Controller
// ──────────────────────────────────────────────
class PID {
public:
  double kP, kI, kD;
  double integral = 0;
  double lastError = 0;
  double maxIntegral = 100;
  double maxOutput = 12.0;

  PID(double p, double i, double d, double maxOut = 12.0)
      : kP(p), kI(i), kD(d), maxOutput(maxOut) {}

  void reset() { integral = 0; lastError = 0; }

  double update(double error) {
    integral += error;
    integral = clamp(integral, -maxIntegral, maxIntegral);
    double derivative = error - lastError;
    lastError = error;
    double output = error * kP + integral * kI + derivative * kD;
    return clamp(output, -maxOutput, maxOutput);
  }

private:
  double clamp(double value, double lo, double hi) {
    return value < lo ? lo : (value > hi ? hi : value);
  }
};

// ──────────────────────────────────────────────
// Autonomous Routine (everything inside)
// ──────────────────────────────────────────────
void autonomous(void) {


  // Drive lambda
  auto drive = [](double maxVoltage, double distance_cm, double turn_angle_deg) {
    PID drivePID(0.35, 0.0, 0.05, maxVoltage);
    PID turnPID(0.8, 0.0, 0.15, maxVoltage);

    double targetRotations = (distance_cm / WHEEL_CIRCUMFERENCE) * GEAR_RATIO;
    double targetDriveDeg  = targetRotations * 360.0;

    LeftMotor.setPosition(0, rotationUnits::deg);
    RightMotor.setPosition(0, rotationUnits::deg);
    InertialSensor.resetRotation();
    wait(200, msec);

    bool driveDone = (fabs(distance_cm) < 1.0);
    bool turnDone  = (fabs(turn_angle_deg) < 1.0);

    while (!(driveDone && turnDone)) {
      double leftPos  = LeftMotor.position(rotationUnits::deg);
      double rightPos = RightMotor.position(rotationUnits::deg);
      double currentDriveDeg = (leftPos + rightPos) / 2.0;  // average of both sides
      double currentTurnDeg  = InertialSensor.rotation(rotationUnits::deg);

      double driveError = targetDriveDeg - currentDriveDeg;
      double turnError  = turn_angle_deg - currentTurnDeg;

      double driveOut = drivePID.update(driveError);
      double turnOut  = turnPID.update(turnError);

      if (fabs(driveError) < 15.0) driveDone = true;
      if (fabs(turnError)  < 2.0)  turnDone  = true;

      if (driveDone) driveOut = 0;
      if (turnDone)  turnOut  = 0;

      double left  = driveOut + turnOut;
      double right = driveOut - turnOut;

      LeftMotor.spin (directionType::fwd, left,  voltageUnits::volt);
      RightMotor.spin(directionType::fwd, right, voltageUnits::volt);

      wait(20, msec);
    }
    LeftMotor.stop();
    RightMotor.stop();
  };

  // Lift lambda
  auto lift = [](double targetDeg, double maxVoltage = 12.0) {
    PID liftPID(0.35, 0.0, 0.05, maxVoltage);
    LiftGroup.resetPosition();
    liftPID.reset();

    while (true) {
      double currentPos = LiftGroup.position(rotationUnits::deg);
      double pitch      = InertialSensor.pitch(rotationUnits::deg);
      double roll       = InertialSensor.roll(rotationUnits::deg);

      bool tipping = (fabs(pitch) > TIP_PITCH_LIMIT) || (fabs(roll) > TIP_ROLL_LIMIT);
      double tipFactor = tipping ? 0.3 : 1.0;

      double heightLimit = maxVoltage;
      if (currentPos > LIFT_TIP_HEIGHT) {
        double t = (currentPos - LIFT_TIP_HEIGHT) / (LIFT_MAX_HEIGHT - LIFT_TIP_HEIGHT);
        t = clamp(t, 0.0, 1.0);
        heightLimit = maxVoltage - (maxVoltage - LIFT_MIN_POWER_TIP) * t;
      }

      double error = targetDeg - currentPos;
      double power = liftPID.update(error);
      power = clamp(power, -heightLimit * tipFactor, heightLimit * tipFactor);

      LiftGroup.spin(directionType::fwd, power, voltageUnits::volt);

      if (fabs(error) < 10.0) break;
      wait(20, msec);
    }
    LiftGroup.stop();
  };

  // Claw lambda
  auto claw = [](bool open) { open ? Claw.open() : Claw.close(); };

  // ── Autonomous sequence ──
  drive(10, 50, 0);
  lift(800, 10);
  claw(true);
  wait(300, msec);
  claw(false);
  wait(300, msec);
  lift(0);
  wait(500, msec);
  drive(10, 0, 90);
}

// ──────────────────────────────────────────────
// Driver Control
// ──────────────────────────────────────────────
void usercontrol(void) {
  PID drivePID(0.35, 0.0, 0.05, 12.0);
  PID liftPID(0.35, 0.0, 0.05, 12.0);

  double liftTarget = 0;
  bool clawOpen = false, clawHeld = false;

  LiftGroup.resetPosition();
  liftTarget = LiftGroup.position(rotationUnits::deg);

  while (true) {
    // Drive
    int fwd = Controller1.Axis3.position();
    int trn = Controller1.Axis1.position();
    int left  = fwd + trn;
    int right = fwd - trn;

    double driveError = LeftMotor.position(rotationUnits::deg) - RightMotor.position(rotationUnits::deg);
    double correction = drivePID.update(driveError);

    left  = clamp(left  - correction, -100, 100);
    right = clamp(right + correction, -100, 100);

    LeftMotor.spin (directionType::fwd, left,  velocityUnits::pct);
    RightMotor.spin(directionType::fwd, right, velocityUnits::pct);

    // Claw
    if (Controller1.ButtonL1.pressing()) {
      if (!clawHeld) {
        clawOpen = !clawOpen;
        clawOpen ? Claw.open() : Claw.close();
        clawHeld = true;
      }
    } else {
      clawHeld = false;
    }

    // Lift
    if (Controller1.ButtonR1.pressing()) { liftTarget = clamp(liftTarget + 15, 10, LIFT_MAX_HEIGHT); }
    else if (Controller1.ButtonR2.pressing()) { liftTarget = clamp(liftTarget - 15, 10, LIFT_MAX_HEIGHT); }

    double currentPos = LiftGroup.position(rotationUnits::deg);
    double pitch      = InertialSensor.pitch(rotationUnits::deg);
    double roll       = InertialSensor.roll(rotationUnits::deg);
    bool tipping = (fabs(pitch) > TIP_PITCH_LIMIT) || (fabs(roll) > TIP_ROLL_LIMIT);
    double tipFactor = tipping ? 0.3 : 1.0;

    double heightLimit = 12.0;
    if (currentPos > LIFT_TIP_HEIGHT) {
      double t = clamp((currentPos - LIFT_TIP_HEIGHT) / (LIFT_MAX_HEIGHT - LIFT_TIP_HEIGHT), 0.0, 1.0);
      heightLimit = 12.0 - (12.0 - LIFT_MIN_POWER_TIP) * t;
    }

    double error = liftTarget - currentPos;
    double power = liftPID.update(error);
    power = clamp(power, -heightLimit * tipFactor, heightLimit * tipFactor);

    LiftGroup.spin(directionType::fwd, power, voltageUnits::volt);

    wait(20, msec);
  }
}

// ──────────────────────────────────────────────
// Main
// ──────────────────────────────────────────────
int main() {
  pre_auton();
  Competition.autonomous(autonomous);
  Competition.drivercontrol(usercontrol);

  while (true) wait(100, msec);
}

// Helper
double clamp(double value, double minimum, double maximum) {
  if (value < minimum) return minimum;
  if (value > maximum) return maximum;
  return value;
}