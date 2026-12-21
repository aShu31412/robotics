#include "main.h"
	
#include "robot-config.h"
#include "pros/adi.hpp"
#include "lemlib/api.hpp"

#include <algorithm>
#include <cmath>

/**
 * A callback function for LLEMU's center button.
 *
 * When this callback is fired, it will toggle line 2 of the LCD text between
 * "I was pressed!" and nothing.
 */
void on_center_button() {
	static bool pressed = false;
	pressed = !pressed;
	if (pressed) {
		pros::lcd::set_text(2, "I was pressed!");
	} else {
		pros::lcd::clear_line(2);
	}
}

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize() {
	pros::lcd::initialize();
	pros::lcd::set_text(1, "9181E on toppp");

	pros::lcd::register_btn1_cb(on_center_button);

	chassis.calibrate();

	// print position to brain screen
	pros::Task screen_task([&]() {
		while (true) {
			pros::lcd::print(0, "X: %f", chassis.getPose().x);
			pros::lcd::print(1, "Y: %f", chassis.getPose().y);
			pros::lcd::print(2, "Theta: %f", chassis.getPose().theta);
			pros::delay(20);
		}
	});
}

/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled() {}

/**
 * Runs after initialize(), and before autonomous when connected to the Field
 * Management System or the VEX Competition Switch. This is intended for
 * competition-specific initialization routines, such as an autonomous selector
 * on the LCD.
 *
 * This task will exit when the robot is enabled and autonomous or opcontrol
 * starts.
 */
void competition_initialize() {}

/**
 * Runs the user autonomous code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the autonomous
 * mode. Alternatively, this function may be called in initialize or opcontrol
 * for non-competition testing purposes.
 *
 * If the robot is disabled or communications is lost, the autonomous task
 * will be stopped. Re-enabling the robot will restart the task, not re-start it
 * from where it left off.
 */
void autonomous() {

chassis.setPose({0, 0, 0});





}

namespace {
pros::Controller master(pros::E_CONTROLLER_MASTER);

const double TIP_PITCH_LIMIT = 12.0;
const double TIP_ROLL_LIMIT = 12.0;
const double tip_stuff = 2.0;

const double CURVE_POWER = 3.5;

const double LIFT_TIP_HEIGHT = 100.0;
const double LIFT_MAX_HEIGHT = 300.0;
const double LIFT_MIN_POWER_TIP = 3.0;

bool clawOpen = false;
bool clawHeld = false;

bool wasTipping = false;

double LiftTracking() {
	return lift.get_position();
}

}

void opcontrol() {
	lift.set_brake_mode_all(pros::MotorBrake::hold);
	left_motor_group.set_brake_mode_all(pros::MotorBrake::coast);
	right_motor_group.set_brake_mode_all(pros::MotorBrake::coast);

	while (true) {
		double rawLeft = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y) / 127.0;
		double rawRight = master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X) / 127.0;
		double leftOut = std::copysign(std::pow(std::abs(rawLeft), CURVE_POWER), rawLeft) * 127.0;
		double rightOut = std::copysign(std::pow(std::abs(rawRight), CURVE_POWER), rawRight) * 127.0;
		chassis.arcade(static_cast<int>(leftOut), static_cast<int>(rightOut));

		// Claw toggle on ButtonDown
		if (master.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN)) {
			if (!clawHeld) {
				clawOpen = !clawOpen;
				claw.set_value(clawOpen);
				clawHeld = true;
			}
		} else {
			clawHeld = false;
		}


		// Manual lift control with improved anti-tip
		double currentPos = LiftTracking();
		double pitch = imu.get_pitch();
		double roll = imu.get_roll();

		// Anti-tip with hysteresis to prevent chattering at the threshold
		bool extremeTip = std::abs(pitch) > TIP_PITCH_LIMIT || std::abs(roll) > TIP_ROLL_LIMIT;
		bool mildTip = std::abs(pitch) > (TIP_PITCH_LIMIT - tip_stuff) ||
		               std::abs(roll) > (TIP_ROLL_LIMIT - tip_stuff);
		bool tipping = extremeTip || (wasTipping && mildTip);
		wasTipping = tipping;

		const double MAX_LIFT_VOLT = 12.0;
		const double TIP_LIMIT_VOLT = 2.0;

		double liftVolt = 0.0;

		if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
			// Lower lift - reduce power as height increases, then boom when tipping
			double limit = MAX_LIFT_VOLT;
			if (currentPos > LIFT_TIP_HEIGHT) {
				double t = std::clamp((currentPos - LIFT_TIP_HEIGHT) / (LIFT_MAX_HEIGHT - LIFT_TIP_HEIGHT), 0.0, 1.0);
				limit = MAX_LIFT_VOLT - (MAX_LIFT_VOLT - LIFT_MIN_POWER_TIP) * t;
			}
			if (tipping) {
				limit = std::min(limit, TIP_LIMIT_VOLT);
			}
			liftVolt = -limit;
			lift.move_voltage(static_cast<std::int32_t>(liftVolt * 1000));
		} else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
			// Raise lift - cut to minimal power when tipping
			liftVolt = tipping ? TIP_LIMIT_VOLT : MAX_LIFT_VOLT;
			lift.move_voltage(static_cast<std::int32_t>(liftVolt * 1000));
		} else {
			lift.set_brake_mode_all(pros::MotorBrake::hold);
			lift.brake();
		}

		pros::delay(20);
	}
}

/**
 * Runs the operator control code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the operator
 * control mode.
 *
 * If no competition control is connected, this function will run immediately
 * following initialize().
 *
 * If the robot is disabled or communications is lost, the
 * operator control task will be stopped. Re-enabling the robot will restart the
 * task, not resume it from where it left off.
 */
void opcontrol() {
	usercontrol();
}
