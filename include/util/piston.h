#pragma once

#include "main.h"

struct Piston {
  pros::adi::DigitalOut adi;
  bool val;
  bool rev;

  Piston(char port, bool rev = false);

  void setVal(bool val2);

  void toggle();
};