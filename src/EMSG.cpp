#include "EMSG.h"

namespace EMSG {
  void clearText() {MSG = "";}
  void addText(std::string str) {
    mutex.lock();
    MSG += str;
    mutex.give();
  }
  void setText(std::string str) {
    mutex.lock();
    MSG = str;
    mutex.give();
  }
}