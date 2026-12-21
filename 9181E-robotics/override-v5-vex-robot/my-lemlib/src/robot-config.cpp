#include "main.h"
#include "robot-config.h"
#include "pros/adi.hpp"
#include "lemlib/api.hpp"
#include "api.h"


// left motor group
pros::MotorGroup left_motor_group({-11,-5}, pros::MotorGears::green);
// right motor group
pros::MotorGroup right_motor_group({12,8}, pros::MotorGears::green);

pros::MotorGroup lift({1,-10}, pros::MotorGears::red);
pros::adi::Pneumatics claw('A', true);

// drivetrain settings
lemlib::Drivetrain drivetrain(&left_motor_group, // left motor group
                              &right_motor_group, // right motor group
                              11.5, // 11.5 inch track width
                              lemlib::Omniwheel::NEW_325, // using new 3.25" omnis
                              333, // drivetrain rpm is 333
                              5 // horizontal drift is 5 (for now)
);

// imu
pros::Imu imu(7);

// odometry settings using the drivetrain motor encoders and IMU
lemlib::TrackingWheel left_tracking_wheel(&left_motor_group, lemlib::Omniwheel::NEW_325, -5.75, 333);
lemlib::TrackingWheel right_tracking_wheel(&right_motor_group, lemlib::Omniwheel::NEW_325, 5.75, 333);
lemlib::OdomSensors sensors(&left_tracking_wheel, // left drivetrain encoders
                            &right_tracking_wheel, // right drivetrain encoders
                            nullptr, // horizontal tracking wheel 1 (none)
                            nullptr, // horizontal tracking wheel 2 (none)
                            &imu); // inertial sensor

// lateral PID controller
lemlib::ControllerSettings lateral_controller(10, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              3, // derivative gain (kD)
                                              3, // anti windup
                                              1, // small error range, in inches
                                              100, // small error range timeout, in milliseconds
                                              3, // large error range, in inches
                                              500, // large error range timeout, in milliseconds
                                              20 // maximum acceleration (slew)
);

// angular PID controller
lemlib::ControllerSettings angular_controller(2, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              10, // derivative gain (kD)
                                              3, // anti windup
                                              1, // small error range, in degrees
                                              100, // small error range timeout, in milliseconds
                                              3, // large error range, in degrees
                                              500, // large error range timeout, in milliseconds
                                              0 // maximum acceleration (slew)
);

// exponential drive curves
lemlib::ExpoDriveCurve throttle_curve(5, 12, 1.132);
lemlib::ExpoDriveCurve steer_curve(5, 12, 1.3);

// create the chassis
lemlib::Chassis chassis(drivetrain, // drivetrain settings
                        lateral_controller, // lateral PID settings
                        angular_controller, // angular PID settings
                        sensors, // odometry sensors
                        &throttle_curve, // throttle drive curve
                        &steer_curve // steer drive curve
);

