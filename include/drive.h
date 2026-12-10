#pragma once

#include "main.h"

namespace Drive {
  // devices
  inline pros::Controller primary(pros::E_CONTROLLER_MASTER);
  inline pros::Motor M1(-18);
  inline pros::Motor M2(8);
  inline pros::Motor M3(10);
  inline pros::Motor M4(-20);
  inline pros::Motor MC1(-16);
  inline pros::Motor MC2(6);
  inline pros::Motor MC3(-7);
  inline pros::Motor MB1(-1);
  inline pros::Motor MB2(11);
  inline pros::Rotation R1(19);
  inline pros::Rotation R2(9);
  inline pros::adi::DigitalOut claw('A');
  extern pros::Imu imu;

  // values
  inline double tarAngle = 0;

  void brake();
  void brake(pros::motor_brake_mode_e_t mode);
  void setBrakeMode(pros::motor_brake_mode_e_t mode);
  void setBrakeMode(pros::MotorBrake mode);

  void mv(float mv1, float mv2, float mv3, float mv4);
  
  void initBar();
  double getBar();
  void setBar(double angle);
  void mvBar(double mv);

  void analog(bool fieldCentric = true);
  void digital(uint8_t prev);
}