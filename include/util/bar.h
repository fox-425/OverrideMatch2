#pragma once

#include "pros/motors.hpp"
#include "config.h"
#include "pid.h"
#include <cstdint>

struct Bar {
  pros::Motor MB1;
  pros::Motor MB2;
  float kp;
  PID pid;
  uint32_t delay;
  int32_t timeOut;
  double lastTarA;
  
  // consts
  static constexpr double A_LOW = -420;
  static constexpr double A_HIGH = -90;
  static constexpr double A_INTAKE = 410;
  
  Bar(float kp=35, float ki=0, float kd=50);

  double getAngle();
  void setTarA(double tarA);

  void init();
};