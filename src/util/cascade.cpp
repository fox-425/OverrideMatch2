#include "util/cascade.h"

Cascade::Cascade(Dist& DC, float kp, float ki, float kd):
  DC(DC),
  MC1(portMC1), MC2(portMC2), MC3(portMC3),
  kp(kp),
  pid(0, kp, ki, kd, false),
  delay(0), timeOut(-10), spinB(false), spinMV(0), lastTar(0), bias(0)
{
  pid.setIntegral(0, 1500);
  pid.setExit(1200, 0.25, 0, 100, 0);
}

double Cascade::getExt() {return (MC1.get_position()+MC2.get_position())/2.0*0.25*8+bias;}
void Cascade::setTar(double tar) {pid.setTarget(tar);lastTar = tar;}
void Cascade::moveTar(double dExt) {
  double next = getExt()+dExt;
  pid.setTarget(next);
  lastTar = next;
}
void Cascade::mvTar(double mvs) {
  double ext = getExt();
  pid.setTarget(ext+mvs/kp);
  lastTar = ext;
}
void Cascade::spin(int32_t mv) {spinB = true; spinMV = mv;}
void Cascade::hold() {if(timeOut==0){pid.setTarget(getExt());}}

void Cascade::init() {
  MC1.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  MC2.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  MC3.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  MC1.set_encoder_units(pros::E_MOTOR_ENCODER_ROTATIONS);
  MC2.set_encoder_units(pros::E_MOTOR_ENCODER_ROTATIONS);
  MC3.set_encoder_units(pros::E_MOTOR_ENCODER_ROTATIONS);
	MC1.set_gearing(pros::E_MOTOR_GEAR_BLUE);
	MC2.set_gearing(pros::E_MOTOR_GEAR_BLUE);
	MC3.set_gearing(pros::E_MOTOR_GEAR_BLUE);
  MC1.tare_position();
	MC2.tare_position();
	MC3.tare_position();
  while(true) {
    // if (DC.getIN() < 5) {
    //   MC1.tare_position();
    //   MC2.tare_position();
    //   MC3.tare_position();
    //   bias = DC.getIN()-DC_OFF_IN;
    // }

    if (spinB) {
      MC3.set_current_limit(AMP_LIMIT_SPIN);
      MC3.move_voltage(spinMV);

      MC1.brake();
      MC2.brake();

      spinB = false;
      pros::delay(10);
      continue;
    } else {
      if (delay > 0) {delay -= 10;pros::delay(10);continue;}
      if (timeOut == 0) {hold();}
    }
    double out = pid.update(pros::millis(), getExt()).out;

    if (out >= 0) {
      MC1.set_current_limit(AMP_LIMIT_UP);
      MC2.set_current_limit(AMP_LIMIT_UP);
      MC3.set_current_limit(AMP_LIMIT_UP);
      MC3.move_voltage(out);
    } else {
      MC1.set_current_limit(AMP_LIMIT_DOWN);
      MC2.set_current_limit(AMP_LIMIT_DOWN);
      MC3.set_current_limit(AMP_LIMIT_DOWN);
      MC3.brake();
    }
    MC1.move_voltage(out);
    MC2.move_voltage(out);

    if (spinB) {spinB = false;}
    if (timeOut > 0) {timeOut -= 10;}
    pros::delay(10);
  }
}