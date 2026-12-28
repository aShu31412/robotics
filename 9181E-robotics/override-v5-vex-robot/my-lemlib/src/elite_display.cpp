#include "elite_display.hpp"

#include "main.h"
#include "robot-config.h"
#include "elite_image.hpp"
#include "pros/rtos.hpp"

#include <cmath>

namespace {
pros::Controller diagnosticController(pros::E_CONTROLLER_MASTER);
pros::Mutex stateMutex;
pros::Mutex lvglMutex;

lv_obj_t *eliteImage = nullptr;
lv_obj_t *telemetryView = nullptr;
lv_obj_t *xPositionValue = nullptr;
lv_obj_t *yPositionValue = nullptr;
lv_obj_t *headingValue = nullptr;
lv_obj_t *pitchValue = nullptr;
lv_obj_t *driveStatus = nullptr;
lv_obj_t *runtimeStatus = nullptr;

elite_display::ControllerSnapshot controllerSnapshot;
bool telemetryVisible = false;

class MutexGuard {
  public:
	explicit MutexGuard(pros::Mutex &mutex) : mutex(mutex) {
		this->mutex.take();
	}

	~MutexGuard() {
		mutex.give();
	}

	MutexGuard(const MutexGuard &) = delete;
	MutexGuard &operator=(const MutexGuard &) = delete;

  private:
	pros::Mutex &mutex;
};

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

	lv_obj_t *titleLabel = lv_label_create(card);
	lv_label_set_text(titleLabel, title);
	lv_obj_set_style_text_color(titleLabel, lv_color_hex(0xF5C451), LV_PART_MAIN);
	lv_obj_set_style_text_font(titleLabel, &lv_font_montserrat_14, LV_PART_MAIN);
	lv_obj_set_pos(titleLabel, 8, 3);

	lv_obj_t *valueLabel = lv_label_create(card);
	lv_obj_set_style_text_color(valueLabel, lv_color_hex(0xF3F5F7), LV_PART_MAIN);
	lv_obj_set_style_text_font(valueLabel, &lv_font_montserrat_20, LV_PART_MAIN);
	lv_obj_set_pos(valueLabel, 8, 28);
	return valueLabel;
}

void telemetryLoop() {
	bool lastTelemetryVisible = false;
	while (true) {
		elite_display::ControllerSnapshot controls;
		bool showTelemetry;
		{
			MutexGuard lock(stateMutex);
			controls = controllerSnapshot;
			showTelemetry = telemetryVisible;
		}

		lemlib::Pose pose = chassis.getPose();
		double pitch = imu.get_pitch();
		double liftPosition = lift.get_position();
		bool pitchOk = std::isfinite(pitch);
		bool controllerLinked = diagnosticController.is_connected();
		bool fieldLinked = pros::competition::is_connected();
		const char *competitionMode = pros::competition::is_disabled()
		                                  ? "DISABLED"
		                                  : (pros::competition::is_autonomous() ? "AUTON" : "DRIVER");

		{
			MutexGuard lock(lvglMutex);
			lv_label_set_text_fmt(xPositionValue, "%+.1f", pose.x);
			lv_label_set_text_fmt(yPositionValue, "%+.1f", pose.y);
			lv_label_set_text_fmt(headingValue, "%.1f", pose.theta);

			if (pitchOk) {
				lv_label_set_text_fmt(pitchValue, "%.1f", pitch);
			} else {
				lv_label_set_text(pitchValue, "IMU ERROR");
			}

			lv_label_set_text_fmt(
				driveStatus,
				"LIFT: %.1f DEG  |  LEVELING: %s",
				liftPosition,
				controls.levelingActive ? "ACTIVE" : "READY"
			);

			lv_label_set_text_fmt(
				runtimeStatus,
				"CTRL:%s FIELD:%s MODE:%s DRIVER:%s\nLY:%d RX:%d X%d D%d L%d R%d",
				controllerLinked ? "LINKED" : "NO LINK",
				fieldLinked ? "LINKED" : "NO FMS",
				competitionMode,
				controls.driverActive ? "RUN" : "STOP",
				controls.leftY,
				controls.rightX,
				controls.buttonX,
				controls.buttonDown,
				controls.buttonL1,
				controls.buttonR1
			);

			if (showTelemetry != lastTelemetryVisible) {
				if (showTelemetry) {
					lv_obj_add_flag(eliteImage, LV_OBJ_FLAG_HIDDEN);
					lv_obj_remove_flag(telemetryView, LV_OBJ_FLAG_HIDDEN);
					lv_obj_add_flag(runtimeStatus, LV_OBJ_FLAG_HIDDEN);
				} else {
					lv_obj_remove_flag(eliteImage, LV_OBJ_FLAG_HIDDEN);
					lv_obj_add_flag(telemetryView, LV_OBJ_FLAG_HIDDEN);
					lv_obj_remove_flag(runtimeStatus, LV_OBJ_FLAG_HIDDEN);
				}
				lastTelemetryVisible = showTelemetry;
			}
		}

		pros::delay(100);
	}
}
}

namespace elite_display {

void initialize() {
	pros::lcd::initialize();

	MutexGuard lock(lvglMutex);
	lv_obj_t *screen = lv_screen_active();
	lv_obj_clean(screen);
	lv_obj_set_style_bg_color(screen, lv_color_hex(0x10141C), LV_PART_MAIN);
	lv_obj_set_style_bg_opa(screen, LV_OPA_COVER, LV_PART_MAIN);

	eliteImage = lv_image_create(screen);
	lv_image_set_src(eliteImage, &elite_image);
	lv_obj_center(eliteImage);

	telemetryView = lv_obj_create(screen);
	lv_obj_set_size(telemetryView, LV_HOR_RES, LV_VER_RES);
	lv_obj_set_style_bg_color(telemetryView, lv_color_hex(0x10141C), LV_PART_MAIN);
	lv_obj_set_style_bg_opa(telemetryView, LV_OPA_COVER, LV_PART_MAIN);
	lv_obj_set_style_border_width(telemetryView, 0, LV_PART_MAIN);
	lv_obj_set_style_radius(telemetryView, 0, LV_PART_MAIN);
	lv_obj_set_style_pad_all(telemetryView, 0, LV_PART_MAIN);
	lv_obj_add_flag(telemetryView, LV_OBJ_FLAG_HIDDEN);

	lv_obj_t *brand = lv_label_create(telemetryView);
	lv_label_set_text(brand, "ELITE");
	lv_obj_set_style_text_color(brand, lv_color_hex(0xF5C451), LV_PART_MAIN);
	lv_obj_set_style_text_font(brand, &lv_font_montserrat_20, LV_PART_MAIN);
	lv_obj_set_pos(brand, 14, 8);

	lv_obj_t *subtitle = lv_label_create(telemetryView);
	lv_label_set_text(subtitle, "LIVE ROBOT TELEMETRY");
	lv_obj_set_style_text_color(subtitle, lv_color_hex(0xAAB4C3), LV_PART_MAIN);
	lv_obj_set_style_text_font(subtitle, &lv_font_montserrat_14, LV_PART_MAIN);
	lv_obj_set_pos(subtitle, 86, 15);

	const int32_t margin = 12;
	const int32_t gap = 12;
	const int32_t cardWidth = (LV_HOR_RES - margin * 2 - gap) / 2;
	const int32_t rightX = margin + cardWidth + gap;
	const int32_t secondRowY = 140;

	xPositionValue = createTelemetryCard(telemetryView, "X POSITION  /  IN", margin, 54, cardWidth);
	yPositionValue = createTelemetryCard(telemetryView, "Y POSITION  /  IN", rightX, 54, cardWidth);
	headingValue = createTelemetryCard(telemetryView, "HEADING  /  DEG", margin, secondRowY, cardWidth);
	pitchValue = createTelemetryCard(telemetryView, "PITCH  /  DEG", rightX, secondRowY, cardWidth);

	driveStatus = lv_label_create(telemetryView);
	lv_obj_set_style_text_color(driveStatus, lv_color_hex(0x7F8A9A), LV_PART_MAIN);
	lv_obj_set_style_text_font(driveStatus, &lv_font_montserrat_14, LV_PART_MAIN);
	lv_obj_align(driveStatus, LV_ALIGN_BOTTOM_MID, 0, -4);

	runtimeStatus = lv_label_create(screen);
	lv_obj_set_size(runtimeStatus, LV_HOR_RES - 16, 40);
	lv_obj_set_style_bg_color(runtimeStatus, lv_color_hex(0x10141C), LV_PART_MAIN);
	lv_obj_set_style_bg_opa(runtimeStatus, LV_OPA_COVER, LV_PART_MAIN);
	lv_obj_set_style_radius(runtimeStatus, 4, LV_PART_MAIN);
	lv_obj_set_style_pad_all(runtimeStatus, 4, LV_PART_MAIN);
	lv_obj_set_style_text_color(runtimeStatus, lv_color_hex(0xF5C451), LV_PART_MAIN);
	lv_obj_set_style_text_font(runtimeStatus, &lv_font_montserrat_14, LV_PART_MAIN);
	lv_obj_align(runtimeStatus, LV_ALIGN_BOTTOM_MID, 0, -4);
}

void startTelemetry() {
	pros::Task telemetryTask([]() { telemetryLoop(); });
}

void publishControllerSnapshot(const ControllerSnapshot &snapshot) {
	MutexGuard lock(stateMutex);
	controllerSnapshot = snapshot;
}

void setDriverControlActive(bool active) {
	MutexGuard lock(stateMutex);
	controllerSnapshot.driverActive = active;
}

void toggleTelemetryView() {
	MutexGuard lock(stateMutex);
	telemetryVisible = !telemetryVisible;
}

}
