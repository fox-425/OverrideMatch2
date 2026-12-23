#pragma once

#include "main.h"
#include "util/cascade.h"
#include "util/bar.h"
#include "util/piston.h"
#include "util/color.h"

struct Drive {
  // devices
  pros::Motor M1;
  pros::Motor M2;
  pros::Motor M3;
  pros::Motor M4;
  Cascade& cas;
  Bar& bar;
  Piston& claw;
  Color& color;
  // extern pros::Imu imu;

  Drive(Cascade& cas, Bar& bar, Piston& claw, Color& color);

  void brake();
  void brake(pros::motor_brake_mode_e_t mode);
  void setBrakeMode(pros::motor_brake_mode_e_t mode);
  void setBrakeMode(pros::MotorBrake mode);

  void mv(float mv1, float mv2, float mv3, float mv4);
};