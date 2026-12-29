#pragma once

#include "main.h"
#include "tracking/odom.h"
#include "tracking/ekf.hpp"

namespace Tracker {
  extern pros::Imu imu;
  inline constexpr double qx = 0.01;
  inline constexpr double qy = 0.01;
  inline constexpr double qrot = 0.01;
  inline constexpr double imuNoise = 0.01;

  inline double x = 0;
  inline double y = 0;
  inline double rot = 0;

  void initialize();

  void setPos(double x, double y, double rot);

  void distReset(
    bool useD1,
    bool useD2,
    bool useD3,
    bool useD4
  );
}