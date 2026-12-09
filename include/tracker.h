#pragma once

#include "main.h"
#include "odom.h"
#include "ekf.hpp"

namespace Tracker {
  extern pros::Imu imu;
  inline constexpr double qx = 0.01;
  inline constexpr double qy = 0.01;
  inline constexpr double qrot = 0.01;
  inline constexpr double imuNoise = 0.01;

  inline double x;
  inline double y;
  inline double rot;

  void initialize();

  void setPos(double x, double y, double rot);
}