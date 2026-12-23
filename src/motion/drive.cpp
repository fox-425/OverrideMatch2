#include "motion/drive.h"
#include "odom.h"
#include "pid.h"
#include "EMSG.h"

extern pros::Distance D3;

Drive::Drive(Cascade& cas, Bar& bar, Piston& claw, Color& color):
  M1(portM1), M2(portM2), M3(portM3), M4(portM4),
  cas(cas), bar(bar),
  claw(claw), // 'A'
  color(color)
{}

void Drive::brake() {
  M1.brake();
  M2.brake();
  M3.brake();
  M4.brake();
}
void Drive::brake(pros::motor_brake_mode_e_t mode) {
  pros::MotorBrake prev = M1.get_brake_mode();
  setBrakeMode(mode);
  brake();
  setBrakeMode(prev);
}
void Drive::setBrakeMode(pros::motor_brake_mode_e_t mode) {
  M1.set_brake_mode(mode);
  M2.set_brake_mode(mode);
  M3.set_brake_mode(mode);
  M4.set_brake_mode(mode);
}
void Drive::setBrakeMode(pros::MotorBrake mode) {
  M1.set_brake_mode(mode);
  M2.set_brake_mode(mode);
  M3.set_brake_mode(mode);
  M4.set_brake_mode(mode);
}

void Drive::mv(float mv1, float mv2, float mv3, float mv4) {
  M1.move_voltage(mv1);
  M2.move_voltage(mv2);
  M3.move_voltage(mv3);
  M4.move_voltage(mv4);
}