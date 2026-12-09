#include "main.h"

#ifndef __ARM_NEON__
#error NEON is not enabled
#endif

#include <arm_neon.h>

void test() {
	float32x4_t a = vdupq_n_f32(1.0f);
}

pros::Motor M1(18);
pros::Motor M2(8);
pros::Motor M3(10);
pros::Motor M4(20);
pros::Motor MC1(-16);
pros::Motor MC2(6);
pros::Motor MC3(-7);
pros::Motor MB1(1);
pros::Motor MB2(-11);
pros::Rotation R1(19);
pros::Rotation R2(9);

pros::Controller primary(pros::E_CONTROLLER_MASTER);

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize() {
	MC1.set_encoder_units(pros::E_MOTOR_ENCODER_ROTATIONS);
	MC2.set_encoder_units(pros::E_MOTOR_ENCODER_ROTATIONS);
	MC3.set_encoder_units(pros::E_MOTOR_ENCODER_ROTATIONS);
	MB1.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);
	MB2.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);
	MC1.tare_position();
	MC2.tare_position();
	MC3.tare_position();
	MC1.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	MC2.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	MC3.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	MB1.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
	MB2.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
	MB1.brake();
	MB2.brake();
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
		bool R1 = primary.get_digital(pros::E_CONTROLLER_DIGITAL_R1);
		bool R2 = primary.get_digital(pros::E_CONTROLLER_DIGITAL_R2);
		bool L1 = primary.get_digital(pros::E_CONTROLLER_DIGITAL_L1);
		bool B2 = primary.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT);
		bool Y = primary.get_digital(pros::E_CONTROLLER_DIGITAL_Y);

		if (R1 && !R2) {
			MC1.set_current_limit(2500);
			MC2.set_current_limit(2500);
			MC3.set_current_limit(2500);
			MC1.move_voltage(12000);
			MC2.move_voltage(12000);
			MC3.move_voltage(12000);
		} else if (R2 && !R1) {
			MC1.set_current_limit(1500);
			MC2.set_current_limit(1500);
			MC3.set_current_limit(1500);
			MC1.move_voltage(-12000);
			MC2.move_voltage(-12000);
			MC3.move_voltage(-12000);
		} else if (L1) {
			MC3.set_current_limit(2500);
			MC3.move_voltage(-12000);
		} else {
			MC1.brake();
			MC2.brake();
			MC3.brake();
		}

		if (B2 && !Y) {
			MB1.move_voltage(12000);
			MB2.move_voltage(12000);
		} else if (Y && !B2) {
			MB1.move_voltage(-12000);
			MB2.move_voltage(-12000);
		} else {
			MB1.brake();
			MB2.brake();
		}

		double ext = (MC1.get_position()+MC2.get_position())/2.0*0.25*8;
		double ang = (MB1.get_position()+MB2.get_position())/2.0/3.0;

		pros::screen::erase();
		pros::screen::print(pros::E_TEXT_SMALL, 0, "%02d %06d", (uint32_t)MC1.get_temperature(), MC1.get_voltage());
		pros::screen::print(pros::E_TEXT_SMALL, 1, "%02d %06d", (uint32_t)MC2.get_temperature(), MC2.get_voltage());
		pros::screen::print(pros::E_TEXT_SMALL, 2, "%02d %06d", (uint32_t)MC3.get_temperature(), MC3.get_voltage());
		pros::screen::print(pros::E_TEXT_SMALL, 3, "%02d %06d", (uint32_t)MB1.get_temperature(), MB1.get_voltage());
		pros::screen::print(pros::E_TEXT_SMALL, 4, "%02d %06d", (uint32_t)MB2.get_temperature(), MB2.get_voltage());
		pros::screen::print(pros::E_TEXT_SMALL, 5, "%05.2f", ext);
		pros::screen::print(pros::E_TEXT_SMALL, 6, "%06.2f", ang);

		pros::delay(10);
	}
}