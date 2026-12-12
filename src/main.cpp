#include "vex.h"
#include "robot-config.h"
#include <math.h>
#include <cmath>

using namespace vex;

competition Competition;

const double WHEEL_DIAMETER_IN   = 3.25;
const double WHEEL_CIRCUMFERENCE = WHEEL_DIAMETER_IN * 3.14159265358979323846;
const double GEAR_RATIO          = 60.0 / 36.0;

const double LIFT_MAX_HEIGHT     = 500.0;
const double LIFT_TIP_HEIGHT     = 112.0;
const double LIFT_MIN_POWER_TIP  = 4.0;
const double LIFT_DEG_PER_INCH   = 10.0;  // degrees of motor rotation per inch of lift travel

const double TIP_PITCH_LIMIT     = 10.0;
const double TIP_ROLL_LIMIT      = 10.0;

int errorLift = 5;
double matchloadinch = -3.4;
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

// Returns the latest tracked lift position in inches
double LiftTracking() {
  liftMutex.lock();
  double latestHeightInch = Liftheight / LIFT_DEG_PER_INCH;
  liftMutex.unlock();
  return latestHeightInch;
}

// Moves the lift toward matchloadinch within errorLift tolerance
void LiftMatchLoad() {
  double currentHeight = LiftTracking();
  double diff = matchloadinch - currentHeight;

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

// Brief lift toggle macro
void LiftToggle(){
  LiftGroup.spin(directionType::rev, 11.0, voltageUnits::volt);
  wait(700, msec);
  LiftGroup.stop(brakeType::hold);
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
};

void driveStraight(double maxVoltage, double distance_deg) {
  PID drivePID(0.35, 0.0, 0.05, maxVoltage);
  double targetDriveDeg = distance_deg;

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

    if (fabs(driveError) < 10.0) {
      LeftMotor.stop();
      RightMotor.stop();
      break;
    }

    LeftMotor.spin(directionType::fwd, driveOut, voltageUnits::volt);
    RightMotor.spin(directionType::fwd, driveOut, voltageUnits::volt);
    wait(20, msec);
  }

  // Heading correction with timeout
  int correctionTicks = 0;
  while (fabs(InertialSensor.rotation(rotationUnits::deg)) > 2.0 && correctionTicks < 100) {
    double err = InertialSensor.rotation(rotationUnits::deg);
    double out = err * 0.4;
    if (out > 4.0) out = 4.0;
    if (out < -4.0) out = -4.0;
    LeftMotor.spin(directionType::fwd, -out, voltageUnits::volt);
    RightMotor.spin(directionType::fwd, out, voltageUnits::volt);
    wait(20, msec);
    correctionTicks++;
  }
  LeftMotor.stop();
  RightMotor.stop();
}

void turnToAngle(double maxVoltage, double turn_angle_deg) {
  PID turnPID(0.8, 0.0, 0.15, maxVoltage);
  InertialSensor.resetRotation();
  wait(200, msec);

  while (true) {
    double currentTurnDeg = InertialSensor.rotation(rotationUnits::deg);
    double turnError = turn_angle_deg - currentTurnDeg;
    double turnOut = turnPID.update(turnError);

    if (fabs(turnError) < 2.0) {
      LeftMotor.stop();
      RightMotor.stop();
      break;
    }

    LeftMotor.spin(directionType::fwd, turnOut, voltageUnits::volt);
    RightMotor.spin(directionType::fwd, -turnOut, voltageUnits::volt);
    wait(20, msec);
  }
  LeftMotor.stop();
  RightMotor.stop();




}

void driveStraightSimple(double voltage, double duration_ms) {
  double direction = (voltage >= 0) ? 1.0 : -1.0;
  double magnitude = fabs(voltage);

  LeftMotor.spin(directionType::fwd, magnitude * direction, voltageUnits::volt);
  RightMotor.spin(directionType::fwd, magnitude * direction, voltageUnits::volt);

  wait(duration_ms, msec);

  LeftMotor.stop(brakeType::brake);
  RightMotor.stop(brakeType::brake);
}

  LeftMotor.stop(brakeType::brake);
  RightMotor.stop(brakeType::brake);





}


void liftTo(double targetInch, double maxVoltage = 12.0) {
  double targetDeg = targetInch * LIFT_DEG_PER_INCH;
  PID liftPID(0.50, 0.0, 0.05, maxVoltage);
  LiftGroup.resetPosition();
  liftPID.reset();

  while (true) {
    double currentPos = LiftTracking();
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

    double currentDeg = currentPos * LIFT_DEG_PER_INCH;
    double error = targetDeg - currentDeg;
    double power = liftPID.update(error);
    power = clamp(power, -heightLimit * tipFactor, heightLimit * tipFactor);

    LiftGroup.spin(directionType::fwd, power, voltageUnits::volt);

    if (fabs(error) < 10.0) break;
    wait(20, msec);
  }
  LiftGroup.stop();
}

void clawSet(bool open) {
  open ? Claw.open() : Claw.close();
}

// --- Async helpers ---
// Usage: thread t = asyncDriveStraight(10, -20);  // runs in background
//        thread u = asyncLiftTo(25.0);              // runs in background
// Then call t.join() / u.join() to wait for completion.

struct DriveStraightArgs { double maxVoltage; double distance_in; };
int driveStraightTask(void* arg) {
  DriveStraightArgs* a = (DriveStraightArgs*)arg;
  driveStraight(a->maxVoltage, a->distance_in);
  return 0;
}
thread asyncDriveStraight(double maxVoltage, double distance_in) {
  DriveStraightArgs* a = new DriveStraightArgs{maxVoltage, distance_in};
  return thread(driveStraightTask, (void*)a);
}

struct TurnArgs { double maxVoltage; double angle_deg; };
int turnTask(void* arg) {
  TurnArgs* a = (TurnArgs*)arg;
  turnToAngle(a->maxVoltage, a->angle_deg);
  return 0;
}
thread asyncTurn(double maxVoltage, double angle_deg) {
  TurnArgs* a = new TurnArgs{maxVoltage, angle_deg};
  return thread(turnTask, (void*)a);
}

struct LiftArgs { double targetInch; double maxVoltage; };
int liftTask(void* arg) {
  LiftArgs* a = (LiftArgs*)arg;
  liftTo(a->targetInch, a->maxVoltage);
  LiftGroup.stop();
  return 0;
}
thread asyncLift(double targetInch, double maxVoltage = 12.0) {
  LiftArgs* a = new LiftArgs{targetInch, maxVoltage};
  return thread(liftTask, (void*)a);
}

struct ClawArgs { bool open; };
int clawTask(void* arg) {
  ClawArgs* a = (ClawArgs*)arg;
  clawSet(a->open);
  return 0;
}
thread asyncClaw(bool open) {
  ClawArgs* a = new ClawArgs{open};
  return thread(clawTask, (void*)a);
}

void autonomous(void) {
  // Auton sequence
liftTo(10, 12);            
LeftMotor.spin(directionType::rev, 12, voltageUnits::volt);
RightMotor.spin(directionType::rev, 12, voltageUnits::volt);
liftTo(15, 12);
liftTo(19, 12);           
LeftMotor.stop();
RightMotor.stop();
LiftGroup.stop();
}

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

      double currentPos = LiftTracking();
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
        LiftGroup.spin(directionType::rev, liftVolt, voltageUnits::volt);
      } else if (Controller1.ButtonR1.pressing()) {
        liftVolt = tipping ? 4.0 : 9.0;
        LiftGroup.spin(directionType::fwd, liftVolt, voltageUnits::volt);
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
