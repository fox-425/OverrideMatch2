#include "main.h"
#include "drive.h"


/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize() {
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
	Drive::MB1.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
	Drive::MB2.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
	Drive::MB1.brake();
	Drive::MB2.brake();

	pros::Task driveTask(Drive::initBar);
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
void autonomous() {}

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
	while(true) {
		pros::screen::erase();
		Drive::digital(0);
		Drive::analog(false);

		double ext = (Drive::MC1.get_position()+Drive::MC2.get_position())/2.0*0.25*8;
		double ang = (Drive::MB1.get_position()+Drive::MB2.get_position())/2.0/3.0;

		pros::screen::print(pros::E_TEXT_SMALL, 0, "%02d %06d", (uint32_t)Drive::MC1.get_temperature(), Drive::MC1.get_voltage());
		pros::screen::print(pros::E_TEXT_SMALL, 1, "%02d %06d", (uint32_t)Drive::MC2.get_temperature(), Drive::MC2.get_voltage());
		pros::screen::print(pros::E_TEXT_SMALL, 2, "%02d %06d", (uint32_t)Drive::MC3.get_temperature(), Drive::MC3.get_voltage());
		pros::screen::print(pros::E_TEXT_SMALL, 3, "%02d %06d", (uint32_t)Drive::MB1.get_temperature(), Drive::MB1.get_voltage());
		pros::screen::print(pros::E_TEXT_SMALL, 4, "%02d %06d", (uint32_t)Drive::MB2.get_temperature(), Drive::MB2.get_voltage());
		pros::screen::print(pros::E_TEXT_SMALL, 5, "%05.2f", ext);
		pros::screen::print(pros::E_TEXT_SMALL, 6, "%06.2f", ang);

		pros::delay(10);
	}
}