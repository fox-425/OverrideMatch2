#pragma once

#include "pros/imu.hpp"

struct Heading {
  pros::Imu imu;
  
  Heading(int port);

  double getRot(bool rads);

  bool is_installed();
  int32_t reset(bool blocking);
  bool is_calibrating();
  int32_t set_rotation(double rot);
};