#include "main.h"
	
#include "robot-config.h"
#include "pros/adi.hpp"
#include "lemlib/api.hpp"
#include "api.h"
#include "elite_image.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>

lv_obj_t *elite_img = nullptr;
lv_obj_t *telemetry_view = nullptr;
lv_obj_t *x_position_value = nullptr;
lv_obj_t *y_position_value = nullptr;
lv_obj_t *heading_value = nullptr;
lv_obj_t *pitch_value = nullptr;
lv_obj_t *drive_status = nullptr;
std::atomic<bool> telemetryVisible{false};
std::atomic<bool> driveCorrectionActive{false};

namespace {
lv_obj_t *createTelemetryCard(lv_obj_t *parent, const char *title, int32_t x, int32_t y, int32_t width) {
	lv_obj_t *card = lv_obj_create(parent);
	lv_obj_set_size(card, width, 72);
	lv_obj_set_pos(card, x, y);
	lv_obj_set_style_bg_color(card, lv_color_hex(0x1C2533), LV_PART_MAIN);
	lv_obj_set_style_bg_opa(card, LV_OPA_COVER, LV_PART_MAIN);
	lv_obj_set_style_border_color(card, lv_color_hex(0x3A4658), LV_PART_MAIN);
	lv_obj_set_style_border_width(card, 1, LV_PART_MAIN);
	lv_obj_set_style_radius(card, 7, LV_PART_MAIN);
	lv_obj_set_style_pad_all(card, 8, LV_PART_MAIN);

	lv_obj_t *title_label = lv_label_create(card);
	lv_label_set_text(title_label, title);
	lv_obj_set_style_text_color(title_label, lv_color_hex(0xF5C451), LV_PART_MAIN);
	lv_obj_set_style_text_font(title_label, &lv_font_montserrat_14, LV_PART_MAIN);
	lv_obj_set_pos(title_label, 8, 3);

	lv_obj_t *value_label = lv_label_create(card);
	lv_obj_set_style_text_color(value_label, lv_color_hex(0xF3F5F7), LV_PART_MAIN);
	lv_obj_set_style_text_font(value_label, &lv_font_montserrat_20, LV_PART_MAIN);
	lv_obj_set_pos(value_label, 8, 28);
	return value_label;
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
	lv_obj_clean(lv_screen_active());
	lv_obj_set_style_bg_color(lv_screen_active(), lv_color_hex(0x10141C), LV_PART_MAIN);
	lv_obj_set_style_bg_opa(lv_screen_active(), LV_OPA_COVER, LV_PART_MAIN);

	elite_img = lv_image_create(lv_screen_active());
	lv_image_set_src(elite_img, &elite_image);
	lv_obj_center(elite_img);

	telemetry_view = lv_obj_create(lv_screen_active());
	lv_obj_set_size(telemetry_view, LV_HOR_RES, LV_VER_RES);
	lv_obj_set_style_bg_color(telemetry_view, lv_color_hex(0x10141C), LV_PART_MAIN);
	lv_obj_set_style_bg_opa(telemetry_view, LV_OPA_COVER, LV_PART_MAIN);
	lv_obj_set_style_border_width(telemetry_view, 0, LV_PART_MAIN);
	lv_obj_set_style_radius(telemetry_view, 0, LV_PART_MAIN);
	lv_obj_set_style_pad_all(telemetry_view, 0, LV_PART_MAIN);
	lv_obj_add_flag(telemetry_view, LV_OBJ_FLAG_HIDDEN);

	lv_obj_t *brand = lv_label_create(telemetry_view);
	lv_label_set_text(brand, "ELITE");
	lv_obj_set_style_text_color(brand, lv_color_hex(0xF5C451), LV_PART_MAIN);
	lv_obj_set_style_text_font(brand, &lv_font_montserrat_20, LV_PART_MAIN);
	lv_obj_set_pos(brand, 14, 8);

	lv_obj_t *subtitle = lv_label_create(telemetry_view);
	lv_label_set_text(subtitle, "LIVE ROBOT TELEMETRY");
	lv_obj_set_style_text_color(subtitle, lv_color_hex(0xAAB4C3), LV_PART_MAIN);
	lv_obj_set_style_text_font(subtitle, &lv_font_montserrat_14, LV_PART_MAIN);
	lv_obj_set_pos(subtitle, 86, 15);

	const int32_t margin = 12;
	const int32_t gap = 12;
	const int32_t card_width = (LV_HOR_RES - margin * 2 - gap) / 2;
	const int32_t right_x = margin + card_width + gap;
	const int32_t second_row_y = 140;

	x_position_value = createTelemetryCard(telemetry_view, "X POSITION  /  IN", margin, 54, card_width);
	y_position_value = createTelemetryCard(telemetry_view, "Y POSITION  /  IN", right_x, 54, card_width);
	heading_value = createTelemetryCard(telemetry_view, "HEADING  /  DEG", margin, second_row_y, card_width);
	pitch_value = createTelemetryCard(telemetry_view, "PITCH  /  DEG", right_x, second_row_y, card_width);

	drive_status = lv_label_create(telemetry_view);
	lv_obj_set_style_text_color(drive_status, lv_color_hex(0x7F8A9A), LV_PART_MAIN);
	lv_obj_set_style_text_font(drive_status, &lv_font_montserrat_14, LV_PART_MAIN);
	lv_obj_align(drive_status, LV_ALIGN_BOTTOM_MID, 0, -4);

	chassis.calibrate();

	pros::Task telemetry_task([&]() {
		bool lastTelemetryVisible = false;
		while (true) {
			lemlib::Pose pose = chassis.getPose();
			lv_label_set_text_fmt(x_position_value, "%+.1f", pose.x);
			lv_label_set_text_fmt(y_position_value, "%+.1f", pose.y);
			lv_label_set_text_fmt(heading_value, "%.1f", pose.theta * 180.0 / M_PI);
			double pitch = imu.get_pitch();
			if (std::isfinite(pitch)) {
				lv_label_set_text_fmt(pitch_value, "%.1f", pitch);
			} else {
				lv_label_set_text(pitch_value, "IMU ERROR");
			}
			lv_label_set_text_fmt(
				drive_status,
				"LIFT: %.1f DEG  |  LEVELING: %s",
				lift.get_position(),
				driveCorrectionActive.load() ? "ACTIVE" : "READY"
			);

			bool showTelemetry = telemetryVisible.load();
			if (showTelemetry != lastTelemetryVisible) {
				if (showTelemetry) {
					lv_obj_add_flag(elite_img, LV_OBJ_FLAG_HIDDEN);
					lv_obj_remove_flag(telemetry_view, LV_OBJ_FLAG_HIDDEN);
				} else {
					lv_obj_remove_flag(elite_img, LV_OBJ_FLAG_HIDDEN);
					lv_obj_add_flag(telemetry_view, LV_OBJ_FLAG_HIDDEN);
				}
				lastTelemetryVisible = showTelemetry;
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

constexpr double tip_pitch_limit = 12.0;
constexpr double tip_roll_limit = 12.0;
constexpr double tip_stuff = 2.0;

constexpr double tip_height = 100.0;
constexpr double lift_max = 300.0;
constexpr double lift_min_power_tip = 3.0;
constexpr double MAX_LIFT_VOLT = 12.0;
constexpr double MAX_LOWER_VOLT = 6.0;
constexpr double TIP_LIMIT_VOLT = 2.0;
constexpr double DRIVE_TIP_CORRECTION_GAIN = 3.0;
constexpr int DRIVE_TIP_MAX_COMMAND = 38;
constexpr int DRIVE_REENABLE_CENTER_THRESHOLD = 10;

bool wasTipping = false;
bool wasDriveCorrecting = false;
bool awaitingDriveNeutral = false;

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

		double pitch = imu.get_pitch();
		double roll = imu.get_roll();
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
		driveCorrectionActive.store(driveTip);

		chassis.arcade(vroom, turn);

		// Toggle the Brain image on Button X
		if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) {
			telemetryVisible.store(!telemetryVisible.load());
		}






		// Claw toggle on ButtonDown
		if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN)) {
			claw.toggle();
		}


		// Manual lift control with anti-tip
		double currentPos = LiftTracking();
		bool sensorError = !std::isfinite(pitch) || !std::isfinite(roll);
		bool extremeTip = sensorError || std::abs(pitch) > tip_pitch_limit || std::abs(roll) > tip_roll_limit;
		bool mildTip = sensorError || std::abs(pitch) > (tip_pitch_limit - tip_stuff) ||
		               std::abs(roll) > (tip_roll_limit - tip_stuff);
		bool tipping = extremeTip || (wasTipping && mildTip);
		wasTipping = tipping;

		double liftVolt = 0.0;

		bool lowerLift = master.get_digital(pros::E_CONTROLLER_DIGITAL_L1);
		bool raiseLift = master.get_digital(pros::E_CONTROLLER_DIGITAL_R1);

		if (lowerLift && !raiseLift) {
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
		} else if (raiseLift && !lowerLift) {
			// Raise lift - cut to minimal power when tipping
			liftVolt = tipping ? TIP_LIMIT_VOLT : MAX_LIFT_VOLT;
			lift.move_voltage(static_cast<std::int32_t>(liftVolt * 1000));
		} else {
			lift.move_voltage(0);
		}

		pros::delay(20);
	}
}

