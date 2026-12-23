#include "util/piston.h"

Piston::Piston(char port, bool rev): 
  adi(pros::adi::DigitalOut(port)), val(false), rev(rev)
{}

void Piston::setVal(bool val2) {
  if (rev) {val2 = !val2;}
  adi.set_value(val2);
  val = val2;
}

void Piston::toggle() {
  val = !val;
  adi.set_value(val);
}