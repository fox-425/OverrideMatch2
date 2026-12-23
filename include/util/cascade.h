#pragma once

#include "pros/motors.hpp"
#include "config.h"
#include "pid.h"
#include "util/dist.h"
#include <cstdint>

struct Cascade {
  Dist& DC;
  pros::Motor MC1;
  pros::Motor MC2;
  pros::Motor MC3;
  float kp;
  PID pid;
  uint32_t delay;
  int32_t timeOut;
  bool spinB;
  int32_t spinMV;
  double lastTar;
  double bias;

  // consts
  static constexpr double DC_OFF_IN = 10.0/25.4;
  static constexpr int32_t SPIN_MV = -12000;
  static constexpr int32_t AMP_LIMIT_UP = 2500;
  static constexpr int32_t AMP_LIMIT_DOWN = 1500;
  static constexpr int32_t AMP_LIMIT_SPIN = 2500;

  Cascade(Dist& DC, float kp=2400, float ki=100, float kd=0);

  double getExt();
  void setTar(double tar);
  void moveTar(double dExt);
  void mvTar(double mvs);
  void spin(int32_t mv = SPIN_MV);
  void hold();

  void init();
};
