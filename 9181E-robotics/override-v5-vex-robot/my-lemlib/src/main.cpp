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

void disabled() {}

void competition_initialize() {}

void autonomous() {
	chassis.setPose({0, 0, 0});
	claw.set_value(true);
	chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
}

namespace {
pros::Controller master(pros::E_CONTROLLER_MASTER);

constexpr double tip_pitch_limit = 12.0;
constexpr double tip_stuff = 2.0;

constexpr double max_lift_volt = 12.0;
constexpr double max_lower_volt = 6.0;
constexpr double drive_tip_correction_gain = 3.0;
constexpr int drive_tip_max_command = 38;
constexpr int drive_reenable_center_threshold = 10;

bool wasDriveCorrecting = false;
bool awaitingDriveNeutral = false;
} // namespace

void opcontrol() {
	lift.set_brake_mode_all(pros::MotorBrake::hold);
	chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);

	while (true) {
		int vroom = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
		int turn = master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);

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
				static_cast<int>(-pitch * drive_tip_correction_gain),
				-drive_tip_max_command,
				drive_tip_max_command
			);
			turn = 0;
			awaitingDriveNeutral = true;
		} else if (awaitingDriveNeutral) {
			if (std::abs(vroom) <= drive_reenable_center_threshold &&
			    std::abs(turn) <= drive_reenable_center_threshold) {
				awaitingDriveNeutral = false;
			} else {
				vroom = 0;
				turn = 0;
			}
		}
		elite_display::setTipCorrectionActive(driveTip);

		chassis.arcade(vroom, turn);

		// Claw toggle on Button DOWN (rising edge)
		if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN)) {
			claw.toggle();
		}

		// Manual lift control (anti-tip removed)
		bool lowerLift = (btnL1 != 0);
		bool raiseLift = (btnR1 != 0);

		if (lowerLift && !raiseLift) {
			lift.move_voltage(static_cast<std::int32_t>(-max_lower_volt * 1000));
		} else if (raiseLift && !lowerLift) {
			lift.move_voltage(static_cast<std::int32_t>(max_lift_volt * 1000));
		} else {
			lift.move_voltage(0);
		}

		pros::delay(20);
	}
}