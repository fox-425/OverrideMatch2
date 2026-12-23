#include "util/bar.h"

Bar::Bar(float kp, float ki, float kd):
  MB1(portMB1), MB2(portMB2),
  kp(kp),
  pid(0, kp, ki, kd, false),
  delay(0), timeOut(-10), lastTarA(0)
{
  pid.setIntegral(0, 1500);
  pid.setExit(0, 0, 0, 0, 0);
}

double Bar::getAngle() {return (double)(MB1.get_position()+MB2.get_position()) / 2.0 - 440;}
void Bar::setTarA(double tarA) {
  pid.setTarget(tarA);
  lastTarA = tarA;
}

void Bar::init() {
  MB1.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  MB2.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	MB1.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);
	MB2.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);
  MB1.tare_position();
  MB2.tare_position();
  while (true) {
    if (delay > 0) {delay -= 10;pros::delay(10);continue;}
    if (timeOut == 0) {setTarA(lastTarA);}

    if (pid.target == A_HIGH) {pid.kp = 150;}
    else {pid.kp = kp;}

    double angle = getAngle();
    double out = pid.update(pros::millis(), angle).out;
    
    double kG = 1500;
    double gV = kG * std::sin(angle/3 * M_PI / 180.0);
    out -= gV;

    MB1.move_voltage(out);
    MB2.move_voltage(out);

    if (timeOut > 0) {timeOut -= 10;}
    pros::delay(10);
  }
}