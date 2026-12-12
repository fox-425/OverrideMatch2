#include "display.h"
#include "drive.h"
#include "tracker.h"
#include "auton.h"
#include "EMSG.h"

extern pros::Imu imu;
extern pros::Distance D1;
extern pros::Distance D2;
extern pros::Distance D3;
extern pros::Distance D4;

namespace Display {
  void initscreen() {
    while (true) {
      double ext = Drive::getCas();
      // EMSG::setText(std::to_string(Auton::getColor()));

      pros::screen::erase();
      pros::screen::print(pros::E_TEXT_SMALL, 0, "%s", EMSG::MSG);
      pros::screen::print(pros::E_TEXT_SMALL, 1, "X Y H: %05.2f %05.2f %05.2f", Tracker::x, Tracker::y, imu.get_heading());
      pros::screen::print(pros::E_TEXT_SMALL, 2, "MC1: %02d %06d", (uint32_t)Drive::MC1.get_temperature(), Drive::MC1.get_voltage());
      pros::screen::print(pros::E_TEXT_SMALL, 3, "MC2: %02d %06d", (uint32_t)Drive::MC2.get_temperature(), Drive::MC2.get_voltage());
      pros::screen::print(pros::E_TEXT_SMALL, 4, "MC3: %02d %06d", (uint32_t)Drive::MC3.get_temperature(), Drive::MC3.get_voltage());
      pros::screen::print(pros::E_TEXT_SMALL, 5, "MB1: %02d %06d", (uint32_t)Drive::MB1.get_temperature(), Drive::MB1.get_voltage());
      pros::screen::print(pros::E_TEXT_SMALL, 6, "MB2: %02d %06d", (uint32_t)Drive::MB2.get_temperature(), Drive::MB2.get_voltage());
      pros::screen::print(pros::E_TEXT_SMALL, 7, "Drive C: %02d %02d %02d %02d", Drive::M1.get_temperature(), Drive::M2.get_temperature(), Drive::M3.get_temperature(), Drive::M4.get_temperature());
		  pros::screen::print(pros::E_TEXT_SMALL, 8, "Drive MV: %07d %07d %07d %07d", Drive::M1.get_voltage(), Drive::M2.get_voltage(), Drive::M3.get_voltage(), Drive::M4.get_voltage());
		  pros::screen::print(pros::E_TEXT_SMALL, 9, "TarA barA: %05.2f %09.2f", Drive::tarAngle, Drive::getBar());
      pros::screen::print(pros::E_TEXT_SMALL, 10, "casMV Ext: %09.2f %05.2f", Drive::casMV, ext);
      pros::screen::print(pros::E_TEXT_SMALL, 11, "Dist: %07.2f %07.2f %07.2f %07.2f", D1.get_distance()/25.4, D2.get_distance()/25.4, D3.get_distance()/25.4, D4.get_distance()/25.4);

      pros::delay(100);
    }
  }
}