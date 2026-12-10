#include "vex.h"
#include "robot-config.h"
#include <math.h>
#include <cmath>

using namespace vex;

competition Competition;

const double WHEEL_DIAMETER_CM   = 3.25 * 2.54;
const double WHEEL_CIRCUMFERENCE = WHEEL_DIAMETER_CM * 3.14159265358979323846;
const double GEAR_RATIO          = 60.0 / 36.0;

const double LIFT_MAX_HEIGHT     = 5000.0;
const double LIFT_TIP_HEIGHT     = 1120.0;
const double LIFT_MIN_POWER_TIP  = 4.0;

const double TIP_PITCH_LIMIT     = 10.0;
const double TIP_ROLL_LIMIT      = 10.0;

int errorLift = 5;
int matchloaddeg = -86;
double Liftheight = 0.0;
bool matchLoadActive = false;
bool matchLoadHeld = false;

mutex liftMutex;

double clamp(double value, double minimum, double maximum);

// Continuously updates Liftheight in the background
int liftTrackingTask() {
  while (true) {
    double leftDeg  = liftMotorLeft.position(rotationUnits::deg);
    double rightDeg = liftMotorRight.position(rotationUnits::deg);
    double avgDeg   = (leftDeg + rightDeg) / 2.0;

    liftMutex.lock();
    Liftheight = avgDeg;
    liftMutex.unlock();

    this_thread::sleep_for(20);
  }
  return 0;
}

// Returns the latest tracked lift position in degrees
int LiftTracking() {
  liftMutex.lock();
  double latestHeight = Liftheight;
  liftMutex.unlock();

  return static_cast<int>(std::round(latestHeight));
}

// Moves the lift toward matchloaddeg within errorLift tolerance
void LiftMatchLoad() {
  int currentHeight = LiftTracking();
  int diff = matchloaddeg - currentHeight;

  if (std::abs(diff) > errorLift) {
    if (diff > 0) {
      LiftGroup.spin(directionType::fwd, 3.0, voltageUnits::volt);
    } else {
      LiftGroup.spin(directionType::rev, 3.0, voltageUnits::volt);
    }
  } else {
    LiftGroup.stop(brakeType::hold);
  }
}

void LiftToggle(){
  LiftGroup.spin(directionType::rev, 11.0, voltageUnits::volt);
  wait(700, msec);
}

void pre_auton(void) {
  LiftGroup.spin(directionType::rev, 100, velocityUnits::pct);
  wait(500, msec);
  LiftGroup.stop();
  LiftGroup.resetPosition();
  liftMotorLeft.setPosition(0, rotationUnits::deg);
  liftMotorRight.setPosition(0, rotationUnits::deg);

  liftMutex.lock();
  Liftheight = 0.0;
  liftMutex.unlock();
}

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

void driveStraight(double maxVoltage, double distance_cm) {
  PID drivePID(0.35, 0.0, 0.05, maxVoltage);
  double targetRotations = (distance_cm / WHEEL_CIRCUMFERENCE) * GEAR_RATIO;
  double targetDriveDeg  = targetRotations * 360.0;

  LeftMotor.setPosition(0, rotationUnits::deg);
  RightMotor.setPosition(0, rotationUnits::deg);
  InertialSensor.resetRotation();
  wait(200, msec);

  while (true) {
    double leftPos  = LeftMotor.position(rotationUnits::deg);
    double rightPos = RightMotor.position(rotationUnits::deg);
    double currentDriveDeg = (leftPos + rightPos) / 2.0;
    double driveError = targetDriveDeg - currentDriveDeg;
    double driveOut = drivePID.update(driveError);

    if (fabs(driveError) < 15.0) {
      LeftMotor.stop();
      RightMotor.stop();
      break;
    }

    LeftMotor.spin (directionType::fwd, driveOut, voltageUnits::volt);
    RightMotor.spin(directionType::fwd, driveOut, voltageUnits::volt);
    wait(20, msec);
  }

  while (fabs(InertialSensor.rotation(rotationUnits::deg)) > 2.0) {
    double err = InertialSensor.rotation(rotationUnits::deg);
    double out = err * 0.4;
    if (out > 4.0) out = 4.0;
    if (out < -4.0) out = -4.0;
    LeftMotor.spin (directionType::fwd, -out, voltageUnits::volt);
    RightMotor.spin(directionType::fwd, out, voltageUnits::volt);
    wait(20, msec);
  }
  LeftMotor.stop();
  RightMotor.stop();
}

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
      double currentDriveDeg = (leftPos + rightPos) / 2.0;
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
      double currentPos = static_cast<double>(LiftTracking());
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

  auto claw = [](bool open) {
    open ? Claw.open() : Claw.close();
  };

  // Auton sequence
  driveStraight(10, 20);
  lift(1000);
  claw(true);

}

// Driver
void usercontrol(void) {
  bool clawOpen = false;
  bool clawHeld = false;

  LiftGroup.setStopping(brakeType::hold);
  LeftMotor.setStopping(brakeType::coast);
  RightMotor.setStopping(brakeType::coast);

  while (true) {
    // Split Arcade Drive
    int fwd = Controller1.Axis3.position() * abs(Controller1.Axis3.position()) * 0.03;
    int trn = Controller1.Axis1.position() * abs(Controller1.Axis1.position()) * 0.008;

    if (abs(fwd) < 5) fwd = 0;
    if (abs(trn) < 5) trn = 0;

    int left  = clamp(fwd + trn, -100, 100);
    int right = clamp(fwd - trn, -100, 100);

    LeftMotor.spin(directionType::fwd, left,  velocityUnits::pct);
    RightMotor.spin(directionType::fwd, right, velocityUnits::pct);

    // Claw toggle
    if (Controller1.ButtonDown.pressing()) {
      if (!clawHeld) {
        clawOpen = !clawOpen;
        clawOpen ? Claw.open() : Claw.close();
        clawHeld = true;
      }
    } else {
      clawHeld = false;
    }

  
    Controller1.ButtonR2.pressed([]() {
      LiftToggle();
    });

    // Match load toggle on ButtonB
    if (Controller1.ButtonB.pressing()) {
      if (!matchLoadHeld) {
        matchLoadActive = !matchLoadActive;
        matchLoadHeld = true;
      }
    } else {
      matchLoadHeld = false;
    }




    // Manual lift overrides match-load auto-positioning
    if (Controller1.ButtonL1.pressing() || Controller1.ButtonR1.pressing()) {
      matchLoadActive = false;

      double currentPos = static_cast<double>(LiftTracking());
      double pitch      = InertialSensor.pitch(rotationUnits::deg);
      double roll       = InertialSensor.roll(rotationUnits::deg);
      bool tipping      = (fabs(pitch) > TIP_PITCH_LIMIT) || (fabs(roll) > TIP_ROLL_LIMIT);

      double liftVolt = 0.0;
      const double MAX_LIFT_VOLT = 12.0;

      if (Controller1.ButtonL1.pressing()) {
        double limit = MAX_LIFT_VOLT;
        if (currentPos > LIFT_TIP_HEIGHT) {
          double t = clamp((currentPos - LIFT_TIP_HEIGHT) / (LIFT_MAX_HEIGHT - LIFT_TIP_HEIGHT), 0.0, 1.0);
          limit = MAX_LIFT_VOLT - (MAX_LIFT_VOLT - LIFT_MIN_POWER_TIP) * t;
        }
        if (tipping) limit = fmin(limit, 3.0);
        liftVolt = limit;
        LiftGroup.spin(directionType::rev, liftVolt * std::abs(liftVolt) * 0.04, voltageUnits::volt);
      } else if (Controller1.ButtonR1.pressing()) {
        liftVolt = tipping ? 3.0 : 6.0;
        LiftGroup.spin(directionType::fwd, liftVolt +1 , voltageUnits::volt);
      }
    } else if (matchLoadActive) {
      LiftMatchLoad();
    } else {
      LiftGroup.stop(brakeType::hold);
    }

    wait(20, msec);
  }
}

int main() {
  pre_auton();
  thread liftTracker(liftTrackingTask);
  Competition.autonomous(autonomous);
  Competition.drivercontrol(usercontrol);

  while (true) {
    wait(100, msec);
  }
}

// Helper
double clamp(double value, double minimum, double maximum) {
  if (value < minimum) return minimum;
  if (value > maximum) return maximum;
  return value;
}
