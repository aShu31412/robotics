#include "main.h"
	
#include "robot-config.h"
#include "pros/adi.hpp"
#include "lemlib/api.hpp"
#include "api.h"
#include "elite_image.hpp"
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

lv_obj_t *elite_img = nullptr;
lv_obj_t *telemetry_label = nullptr;

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize() {
	pros::lcd::initialize();
	lv_obj_clean(lv_screen_active());

	elite_img = lv_image_create(lv_screen_active());
	lv_image_set_src(elite_img, &elite_image);
	lv_obj_center(elite_img);

	telemetry_label = lv_label_create(lv_screen_active());
	lv_obj_align(telemetry_label, LV_ALIGN_TOP_LEFT, 10, 10);
	lv_obj_add_flag(telemetry_label, LV_OBJ_FLAG_HIDDEN);

	chassis.calibrate();

	pros::Task telemetry_task([&]() {
		while (true) {
			if (telemetry_label != nullptr) {
				lemlib::Pose pose = chassis.getPose();
				lv_label_set_text_fmt(
					telemetry_label,
					"X: %.2f\nY: %.2f\nTheta: %.2f\nLift: %.2f",
					pose.x,
					pose.y,
					pose.theta,
					lift.get_position()
				);
			}
			pros::delay(100);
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
claw.set_value(true);







}

namespace {
pros::Controller master(pros::E_CONTROLLER_MASTER);

const double tip_pitch_limit = 12.0;
const double tip_roll_limit = 12.0;
const double tip_stuff = 2.0;

const double tip_height = 100.0;
const double lift_max = 300.0;
const double lift_min_power_tip = 3.0;

bool clawOpen = false;
bool clawHeld = false;
bool eliteImageVisible = true;
bool eliteImageHeld = false;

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
		int vroom = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
		int turn = master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
		chassis.arcade(vroom, turn);

		// Toggle the Brain image on Button X
		if (master.get_digital(pros::E_CONTROLLER_DIGITAL_X)) {
			if (!eliteImageHeld) {
				eliteImageVisible = !eliteImageVisible;
				if (elite_img != nullptr) {
					if (eliteImageVisible) {
						lv_obj_remove_flag(elite_img, LV_OBJ_FLAG_HIDDEN);
						lv_obj_add_flag(telemetry_label, LV_OBJ_FLAG_HIDDEN);
					} else {
						lv_obj_add_flag(elite_img, LV_OBJ_FLAG_HIDDEN);
						lv_obj_remove_flag(telemetry_label, LV_OBJ_FLAG_HIDDEN);
					}
				}
				eliteImageHeld = true;
			}
		} else {
			eliteImageHeld = false;
		}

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
		bool extremeTip = std::abs(pitch) > tip_pitch_limit || std::abs(roll) > tip_roll_limit;
		bool mildTip = std::abs(pitch) > (tip_pitch_limit - tip_stuff) ||
		               std::abs(roll) > (tip_roll_limit - tip_stuff);
		bool tipping = extremeTip || (wasTipping && mildTip);
		wasTipping = tipping;

		const double MAX_LIFT_VOLT = 12.0;
		const double MAX_LOWER_VOLT = 6.0;
		const double TIP_LIMIT_VOLT = 2.0;

		double liftVolt = 0.0;

		if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
			// Lower lift - reduce power as height increases, then boom when tipping
			double limit = MAX_LOWER_VOLT;
			if (currentPos > tip_height) {
				double t = std::clamp((currentPos - tip_height) / (lift_max - tip_height), 0.0, 1.0);
				limit = MAX_LOWER_VOLT - (MAX_LOWER_VOLT - lift_min_power_tip) * t;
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

