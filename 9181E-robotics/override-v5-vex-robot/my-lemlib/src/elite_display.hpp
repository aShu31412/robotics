#pragma once

namespace elite_display {

struct ControllerSnapshot {
	int leftY = 0;
	int rightX = 0;
	int buttonX = 0;
	int buttonDown = 0;
	int buttonL1 = 0;
	int buttonR1 = 0;
	bool driverActive = false;
	bool levelingActive = false;
};

void initialize();
void startTelemetry();
void publishControllerSnapshot(const ControllerSnapshot &snapshot);
void setDriverControlActive(bool active);
void toggleTelemetryView();

}
