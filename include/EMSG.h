#pragma once

#include <string>

namespace EMSG {
  inline std::string MSG = "";

  void clearText();
  void addText(std::string str);
  void setText(std::string str);
}