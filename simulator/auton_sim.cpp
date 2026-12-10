#include <cmath>
#include <cstdio>
#include <vector>
#include <string>

static double clamp(double v, double lo, double hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

struct RobotState {
  double x = 0.0, y = 0.0, heading = 0.0; // heading in degrees
  double liftPos = 0.0;
  bool clawOpen = false;

  double wheelCircumference = 3.25 * 2.54 * 3.14159265358979323846;
  double gearRatio = 60.0 / 36.0;
  double trackWidth = 28.0; // cm between wheels
};

struct PID {
  double kP, kI, kD;
  double integral = 0, lastError = 0, maxIntegral = 100, maxOutput = 12.0;

  PID(double p, double i, double d, double maxOut = 12.0)
      : kP(p), kI(i), kD(d), maxOutput(maxOut) {}

  void reset() { integral = 0; lastError = 0; }

  double update(double error, double dt = 0.02) {
    integral += error * dt;
    integral = clamp(integral, -maxIntegral, maxIntegral);
    double derivative = (error - lastError) / dt;
    lastError = error;
    double output = error * kP + integral * kI + derivative * kD;
    return clamp(output, -maxOutput, maxOutput);
  }
};

// Simulate driveStraight for `steps` iterations, returns final state
RobotState simulateDriveStraight(RobotState r, double maxVoltage, double distance_cm, int steps) {
  PID drivePID(0.35, 0.0, 0.05, maxVoltage);
  double targetRotations = (distance_cm / r.wheelCircumference) * r.gearRatio;
  double targetDriveDeg = targetRotations * 360.0;
  double currentDriveDeg = 0.0;

  double leftMotorPos = 0, rightMotorPos = 0;

  for (int i = 0; i < steps; i++) {
    double driveError = targetDriveDeg - currentDriveDeg;
    double driveOut = drivePID.update(driveError);

    if (std::fabs(driveError) < 15.0) break;

    double left = driveOut, right = driveOut;

    // Convert voltage to roughly deg per 20ms tick (arbitrary scale for simulation)
    double scale = 0.5; // deg per volt per tick
    leftMotorPos += left * scale;
    rightMotorPos += right * scale;
    currentDriveDeg = (leftMotorPos + rightMotorPos) / 2.0;

    // Heading drift simulation: slight random-ish drift corrected by nothing yet
    r.heading += 0.05 * (left - right); // differential causes turn

    // Move forward in world frame based on heading
    double avgDist = ((left + right) / 2.0) * 0.1; // rough cm per tick scaling
    r.x += avgDist * std::cos(r.heading * M_PI / 180.0);
    r.y += avgDist * std::sin(r.heading * M_PI / 180.0);
  }

  // Heading correction phase
  for (int i = 0; i < steps; i++) {
    double err = r.heading;
    double out = err * 0.4;
    if (out > 4.0) out = 4.0;
    if (out < -4.0) out = -4.0;

    if (std::fabs(err) < 2.0) break;

    r.heading -= out * 0.1; // correction reduces heading error
  }

  return r;
}

RobotState simulateTurn(RobotState r, double maxVoltage, double targetDeg, int steps) {
  PID turnPID(0.8, 0.0, 0.15, maxVoltage);
  double current = 0.0;

  for (int i = 0; i < steps; i++) {
    double error = targetDeg - current;
    double out = turnPID.update(error);

    if (std::fabs(error) < 2.0) break;

    // Simulate turning: out volts causes heading change
    current += out * 0.15;
    r.heading += out * 0.15;
  }

  return r;
}

RobotState simulateLift(RobotState r, double targetDeg, double maxVoltage, int steps) {
  PID liftPID(0.35, 0.0, 0.05, maxVoltage);
  liftPID.reset();

  for (int i = 0; i < steps; i++) {
    double currentPos = r.liftPos;
    double error = targetDeg - currentPos;
    double power = liftPID.update(error);
    power = clamp(power, -maxVoltage, maxVoltage);

    if (std::fabs(error) < 10.0) break;

    r.liftPos += power * 0.5; // deg per tick
  }

  return r;
}

void printState(const RobotState& r, const char* label) {
  printf("%s: x=%.2f cm, y=%.2f cm, heading=%.2f deg, lift=%.2f deg, claw=%s\n",
         label, r.x, r.y, r.heading, r.liftPos, r.clawOpen ? "open" : "closed");
}

int main() {
  RobotState r;

  printState(r, "Start");

  // Auton sequence from main.cpp
  r = simulateDriveStraight(r, 10.0, 20.0, 500);
  printState(r, "After driveStraight(10, 20)");

  r = simulateTurn(r, 10.0, 90.0, 500);
  printState(r, "After turnToAngle(10, 90)");

  r = simulateLift(r, 1000.0, 12.0, 500);
  printState(r, "After lift(1000)");

  r.clawOpen = true;
  printState(r, "After claw(true)");

  return 0;
}
