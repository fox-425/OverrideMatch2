#pragma once

#include <string>
#include "pros/rtos.hpp"

namespace EMSG {
  inline std::string MSG = "";
  inline pros::Mutex mutex;

  void clearText();
  void addText(std::string str);
  void setText(std::string str);
}