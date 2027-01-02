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

bool tipCorrectionActive = false;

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

void telemetryLoop() {
	while (true) {
		bool tipActive;
		{
			MutexGuard lock(stateMutex);
			tipActive = tipCorrectionActive;
		}

		lemlib::Pose pose = chassis.getPose();
		double pitch = imu.get_pitch();
		double liftPosition = lift.get_position();

		if (diagnosticController.is_connected()) {
			diagnosticController.print(0, 0, "X:%+5.1f Y:%+5.1f", pose.x, pose.y);
			if (std::isfinite(pitch)) {
				diagnosticController.print(1, 0, "H:%5.1f P:%+5.1f", pose.theta, pitch);
			} else {
				diagnosticController.print(1, 0, "H:%5.1f P:ERROR", pose.theta);
			}
			diagnosticController.print(2, 0, "L:%4.0f  TIP:%-3s", liftPosition, tipActive ? "ON" : "OFF");
		}

		pros::delay(250);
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

	lv_obj_t *eliteImage = lv_image_create(screen);
	lv_image_set_src(eliteImage, &elite_image);
	lv_obj_center(eliteImage);
}

void startTelemetry() {
	pros::Task telemetryTask([]() { telemetryLoop(); });
}

void setTipCorrectionActive(bool active) {
	MutexGuard lock(stateMutex);
	tipCorrectionActive = active;
}

}
