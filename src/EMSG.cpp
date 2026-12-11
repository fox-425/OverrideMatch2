#include "EMSG.h"

namespace EMSG {
  void clearText() {MSG = "";}
  void addText(std::string str) {MSG += str;}
  void setText(std::string str) {MSG = str;}
}