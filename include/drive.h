#pragma once

#include "main.h"

namespace Drive {
  extern pros::Motor M1;
  extern pros::Motor M2;
  extern pros::Motor M3;
  extern pros::Motor M4;

  void mv(Eigen::Vector3d dir);

  void brake();
  void brake(pros::motor_brake_mode_e_t mode);
  void setBrakeMode(pros::motor_brake_mode_e_t mode);
  void setBrakeMode(pros::MotorBrake mode);

  void opcontrol(
    int forward,
    int strafe,
    int turn,
    bool fieldCentric = true
  );
}