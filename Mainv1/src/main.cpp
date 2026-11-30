#include "vex.h"

using namespace vex;

competition Competition;

// ──────────────────────────────────────────────
// Robot Physical Constants
// ──────────────────────────────────────────────
const double WHEEL_DIAMETER_CM   = 3.25 * 2.54;          // 3.25" wheels → cm
const double WHEEL_CIRCUMFERENCE = WHEEL_DIAMETER_CM * 3.14159;
const double GEAR_RATIO          = 60.0 / 36.0;           // motor : wheel

// Lift limits (degrees on lift motor)
const double LIFT_MAX_HEIGHT     = 1680.0;
const double LIFT_TIP_HEIGHT     = 1120.0;
const double LIFT_MIN_POWER_TIP  = 4.0;                   // volts at max height

// Tipping thresholds (degrees from inertial sensor)
const double TIP_PITCH_LIMIT     = 15.0;                  // forward/back tilt
const double TIP_ROLL_LIMIT      = 15.0;                  // side tilt

// ──────────────────────────────────────────────
// PID Controller (reusable)
// ──────────────────────────────────────────────
class PID {
public:
  double kP, kI, kD;
  double integral = 0;
  double lastError = 0;
  double maxIntegral = 100;
  double maxOutput = 12.0;  // volts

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
  double clamp(double v, double lo, double hi) {
    return v < lo ? lo : (v > hi ? hi : v);
  }
};

// ──────────────────────────────────────────────
// Drive Control (uses rotation + inertial sensors)
// ──────────────────────────────────────────────
void driveAuton(double maxVoltage, double distance_cm, double turn_angle_deg) {
  // PID gains
  PID drivePID(0.35, 0.0, 0.05, maxVoltage);
  PID turnPID(0.8,  0.0, 0.15, maxVoltage);

  // Convert distance to rotation sensor degrees
  double targetRotations = (distance_cm / WHEEL_CIRCUMFERENCE) * GEAR_RATIO;
  double targetDriveDeg  = targetRotations * 360.0;

  RotationSensor.resetPosition();
  InertialSensor.resetRotation();
  wait(200, msec);

  bool driveDone = (fabs(distance_cm) < 1.0);
  bool turnDone  = (fabs(turn_angle_deg) < 1.0);

  while (!(driveDone && turnDone)) {
    // Sensor readings
    double currentDriveDeg = RotationSensor.position(rotationUnits::deg);
    double currentTurnDeg  = InertialSensor.rotation(rotationUnits::deg);

    // Errors
    double driveError = targetDriveDeg - currentDriveDeg;
    double turnError  = turn_angle_deg - currentTurnDeg;

    // PID outputs
    double driveOut = drivePID.update(driveError);
    double turnOut  = turnPID.update(turnError);

    // Check done
    if (fabs(driveError) < 15.0) driveDone = true;
    if (fabs(turnError)  < 2.0)  turnDone  = true;

    if (driveDone) driveOut = 0;
    if (turnDone)  turnOut  = 0;

    // Arcade mix
    double left  = driveOut + turnOut;
    double right = driveOut - turnOut;

    LeftMotor.spin (directionType::fwd, left,  voltageUnits::volt);
    RightMotor.spin(directionType::fwd, right, voltageUnits::volt);

    wait(20, msec);
  }

  LeftMotor.stop();
  RightMotor.stop();
}

// ──────────────────────────────────────────────
// Lift Control (PID + inertial tipping protection)
// ──────────────────────────────────────────────
void liftTo(double targetDeg, double maxVoltage = 12.0) {
  PID liftPID(0.35, 0.0, 0.05, maxVoltage);
  LiftGroup.resetPosition();
  liftPID.reset();

  while (true) {
    // Read sensors
    double currentPos = LiftGroup.position(rotationUnits::deg);
    double pitch      = InertialSensor.pitch(rotationUnits::deg);   // forward/back tilt
    double roll       = InertialSensor.roll(rotationUnits::deg);    // side tilt

    // Tipping detection: reduce power if robot is tilting too much
    bool tipping = (fabs(pitch) > TIP_PITCH_LIMIT) || (fabs(roll) > TIP_ROLL_LIMIT);
    double tipFactor = tipping ? 0.3 : 1.0;  // cut power to 30% if tipping

    // Height-based power limit (reduce near top)
    double heightLimit = maxVoltage;
    if (currentPos > LIFT_TIP_HEIGHT) {
      double t = (currentPos - LIFT_TIP_HEIGHT) / (LIFT_MAX_HEIGHT - LIFT_TIP_HEIGHT);
      t = clamp(t, 0.0, 1.0);
      heightLimit = maxVoltage - (maxVoltage - LIFT_MIN_POWER_TIP) * t;
    }

    // PID
    double error = targetDeg - currentPos;
    double power = liftPID.update(error);

    // Apply limits
    power = clamp(power, -heightLimit * tipFactor, heightLimit * tipFactor);

    LiftGroup.spin(directionType::fwd, power, voltageUnits::volt);

    if (fabs(error) < 10.0) break;
    wait(20, msec);
  }
  LiftGroup.stop();
}

// ──────────────────────────────────────────────
// Claw Control
// ──────────────────────────────────────────────
void clawSet(bool open) {
  open ? Claw.open() : Claw.close();
}

// ──────────────────────────────────────────────
// Autonomous Routine
// ──────────────────────────────────────────────
void autonomous(void) {
  driveAuton(10, 50, 0);    // Drive forward 50 cm
  liftTo(800, 10);          // Raise lift to 800°
  clawSet(true);            // Open claw
  wait(300, msec);
  clawSet(false);           // Close claw
  wait(300, msec);
  liftTo(0);                // Lower lift
  wait(500, msec);
  driveAuton(10, 0, 90);    // Turn 90° right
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
    // ── Drive (arcade + straight correction) ──
    int fwd = Controller1.Axis3.position();
    int trn = Controller1.Axis4.position();

    int left  = fwd + trn;
    int right = fwd - trn;

    double driveError = LeftMotor.position(rotationUnits::deg) - RightMotor.position(rotationUnits::deg);
    double correction = drivePID.update(driveError);

    left  = clamp(left  - correction, -100, 100);
    right = clamp(right + correction, -100, 100);

    LeftMotor.spin (directionType::fwd, left,  velocityUnits::pct);
    RightMotor.spin(directionType::fwd, right, velocityUnits::pct);

    // ── Claw toggle (L1) ──
    if (Controller1.ButtonL1.pressing()) {
      if (!clawHeld) {
        clawOpen = !clawOpen;
        clawSet(clawOpen);
        clawHeld = true;
      }
    } else {
      clawHeld = false;
    }

    // ── Lift control (R1/R2) ──
    if (Controller1.ButtonR1.pressing()) {
      liftTarget += 15;
      liftTarget = clamp(liftTarget, 10, LIFT_MAX_HEIGHT);
    } else if (Controller1.ButtonR2.pressing()) {
      liftTarget -= 15;
      liftTarget = clamp(liftTarget, 10, LIFT_MAX_HEIGHT);
    }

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
  Competition.autonomous(autonomous);
  Competition.drivercontrol(usercontrol);
  pre_auton();
  while (true) wait(100, msec);
}

// ──────────────────────────────────────────────
// Pre-Auton (lift calibration)
// ──────────────────────────────────────────────
void pre_auton(void) {
  LiftGroup.spin(directionType::rev, 100, velocityUnits::pct);
  wait(500, msec);
  LiftGroup.stop();
  LiftGroup.resetPosition();
}

// Helper
double clamp(double v, double lo, double hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}