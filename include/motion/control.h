#pragma once

#include "drive.h"

struct Control {
  Drive& chassis;
  pros::Controller primary;
  
  // control values
  std::array<double, 4> prevMVs;
  
  Control(Drive& chassis);

  void scoreLow();
  void scoreHigh();
  
  void analog(bool fieldCentric = false);
  uint8_t digital(uint8_t prev);
};