#include "main.h"
#include "drive.h"
#include "tracker.h"
#include "auton.h"

#include "display.h"
#include "odom.h"
#include "EMSG.h"

pros::Rotation R1(-19);
pros::Rotation R2(-9);
pros::Imu imu(2);
pros::Distance D1(3);
pros::Distance D2(4);
pros::Distance D3(5);
pros::Distance D4(12);
pros::Optical color(21);

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize() {
	Drive::MC1.set_gearing(pros::E_MOTOR_GEAR_BLUE);
	Drive::MC2.set_gearing(pros::E_MOTOR_GEAR_BLUE);
	Drive::MC3.set_gearing(pros::E_MOTOR_GEAR_BLUE);
	Drive::MC1.set_encoder_units(pros::E_MOTOR_ENCODER_ROTATIONS);
	Drive::MC2.set_encoder_units(pros::E_MOTOR_ENCODER_ROTATIONS);
	Drive::MC3.set_encoder_units(pros::E_MOTOR_ENCODER_ROTATIONS);
	Drive::MB1.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);
	Drive::MB2.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);
	Drive::MC1.tare_position();
	Drive::MC2.tare_position();
	Drive::MC3.tare_position();
	Drive::MC1.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	Drive::MC2.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	Drive::MC3.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	Drive::MB1.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	Drive::MB2.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	Drive::MB1.brake();
	Drive::MB2.brake();
	color.set_led_pwm(100);

	R1.reset_position();
	R2.reset_position();
	imu.reset(false);
	while (imu.is_calibrating()) {pros::delay(10);}

	pros::Task driveTask(Drive::initBar);
	pros::Task casdeTask(Drive::initCas);
	pros::Task trackTask(Tracker::initialize);
	pros::Task displTask(Display::initscreen);

	Tracker::setPos(0, 0, 0);
}

/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled() {
	bool useD1 = false;
	bool useD2 = true;
	bool useD3 = true;
	bool useD4 = true;
	while (true) {

		pros::delay(10);
	}
}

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
	Auton::sec15L();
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
	/*
	const double initial_x = Tracker::x;
	const double initial_y = Tracker::y;
	const double initial_rot = Tracker::rot;
	const double start_imu = imu.get_rotation();
	const double start_r1 = R1.get_position();
	const double start_r2 = R2.get_position();

	Drive::mv(3000, -3000, -3000, 3000);
	pros::delay(5000);
	Drive::brake();

	constexpr double pi = M_PI;
	const double delta_theta = (imu.get_rotation() - start_imu) * pi / 180.0;
	const double delta_r1 =
		(R1.get_position() - start_r1) / 100.0 * Odom::odomCirc / 360.0;
	const double delta_r2 =
		(R2.get_position() - start_r2) / 100.0 * Odom::odomCirc / 360.0;

	if (std::isfinite(delta_theta) && std::fabs(delta_theta) >= 0.5) {
		// During an in-place spin, Odom's dist / dTheta + offset term should be zero.
		const double offset_r1 = -delta_r1 / delta_theta;
		const double offset_r2 = -delta_r2 / delta_theta;
		const double average_offset = (offset_r1 - offset_r2) / 2.0;

		if (std::isfinite(offset_r1) && std::isfinite(offset_r2)
				&& std::isfinite(average_offset)) {
			EMSG::setText(std::to_string(average_offset) + "|" + std::to_string(offset_r1) + "|" + std::to_string(offset_r2));
		} else {
			pros::screen::print(pros::E_TEXT_SMALL, 9, "Odom offset calibration invalid");
		}
	} else {
		pros::screen::print(pros::E_TEXT_SMALL, 9, "Odom spin calibration too small");
	}
	*/

	// Tracker::setPos(initial_x, initial_y, initial_rot);

	uint8_t prev = 0;
	Drive::claw.set_value(false);
	while(true) {
		prev = Drive::digital(prev);
		Drive::analog(false);
		pros::delay(10);
	}
}