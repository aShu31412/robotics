#include "main.h"

#include "robot-config.h"
#include "lemlib/api.hpp"
#include "elite_display.hpp"
#include <algorithm>
#include <cmath>

/**
 * Runs initialization code. This occurs as soon as the program is started.
 */
void initialize() {
	elite_display::initialize();
	chassis.calibrate();
	elite_display::startTelemetry();
}

void disabled() {
	elite_display::setDriverControlActive(false);
}

void competition_initialize() {
	elite_display::setDriverControlActive(false);
}

void autonomous() {
	elite_display::setDriverControlActive(false);
	chassis.setPose({0, 0, 0});
	claw.set_value(true);
	chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
}

namespace {
pros::Controller master(pros::E_CONTROLLER_MASTER);

constexpr double tip_pitch_limit = 12.0;
constexpr double tip_stuff = 2.0;

constexpr double MAX_LIFT_VOLT = 12.0;
constexpr double MAX_LOWER_VOLT = 6.0;
constexpr double DRIVE_TIP_CORRECTION_GAIN = 3.0;
constexpr int DRIVE_TIP_MAX_COMMAND = 38;
constexpr int DRIVE_REENABLE_CENTER_THRESHOLD = 10;

bool wasDriveCorrecting = false;
bool awaitingDriveNeutral = false;
} // namespace

void opcontrol() {
	elite_display::setDriverControlActive(true);
	lift.set_brake_mode_all(pros::MotorBrake::hold);
	chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);

	while (true) {
		int vroom = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
		int turn = master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
		int rawVroom = vroom;
		int rawTurn = turn;

		int btnX = master.get_digital(pros::E_CONTROLLER_DIGITAL_X);
		int btnDown = master.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN);
		int btnL1 = master.get_digital(pros::E_CONTROLLER_DIGITAL_L1);
		int btnR1 = master.get_digital(pros::E_CONTROLLER_DIGITAL_R1);

		double pitch = imu.get_pitch();
		bool pitchValid = std::isfinite(pitch);

		bool driveTip = pitchValid &&
		                (std::abs(pitch) > tip_pitch_limit ||
		                 (wasDriveCorrecting && std::abs(pitch) > (tip_pitch_limit - tip_stuff)));
		wasDriveCorrecting = driveTip;

		if (driveTip) {
			vroom = std::clamp(
				static_cast<int>(-pitch * DRIVE_TIP_CORRECTION_GAIN),
				-DRIVE_TIP_MAX_COMMAND,
				DRIVE_TIP_MAX_COMMAND
			);
			turn = 0;
			awaitingDriveNeutral = true;
		} else if (awaitingDriveNeutral) {
			if (std::abs(vroom) <= DRIVE_REENABLE_CENTER_THRESHOLD &&
			    std::abs(turn) <= DRIVE_REENABLE_CENTER_THRESHOLD) {
				awaitingDriveNeutral = false;
			} else {
				vroom = 0;
				turn = 0;
			}
		}
		elite_display::publishControllerSnapshot({
			rawVroom,
			rawTurn,
			btnX,
			btnDown,
			btnL1,
			btnR1,
			true,
			driveTip
		});

		chassis.arcade(vroom, turn);

		// Toggle the Brain telemetry view on Button X (rising edge)
		if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) {
			elite_display::toggleTelemetryView();
		}

		// Claw toggle on Button DOWN (rising edge)
		if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN)) {
			claw.toggle();
		}

		// Manual lift control (anti-tip removed)
		bool lowerLift = (btnL1 != 0);
		bool raiseLift = (btnR1 != 0);

		if (lowerLift && !raiseLift) {
			lift.move_voltage(static_cast<std::int32_t>(-MAX_LOWER_VOLT * 1000));
		} else if (raiseLift && !lowerLift) {
			lift.move_voltage(static_cast<std::int32_t>(MAX_LIFT_VOLT * 1000));
		} else {
			lift.move_voltage(0);
		}

		pros::delay(20);
	}
}