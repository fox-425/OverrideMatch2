#include "display.h"
#include "motion/drive.h"
#include "tracking/tracker.h"
#include "util/heading.h"
#include "auton.h"
#include "EMSG.h"

extern Drive chassis;
extern Heading imu;
extern pros::Distance D1;
extern pros::Distance D2;
extern pros::Distance D3;
extern pros::Distance D4;

namespace Display {
  void initscreen() {
    while (true) {
      double ext = chassis.cas.getExt();
      // EMSG::setText(std::to_string(Auton::getColor()));

      pros::screen::erase();
      pros::screen::print(pros::E_TEXT_SMALL, 0, "%s", EMSG::MSG);
      pros::screen::print(pros::E_TEXT_SMALL, 1, "X Y H: %05.2f %05.2f %05.2f", Tracker::x, Tracker::y, imu.getRot(false));
      pros::screen::print(pros::E_TEXT_SMALL, 2, "MC1: %02d %06d", (uint32_t)chassis.cas.MC1.get_temperature(), chassis.cas.MC1.get_voltage());
      pros::screen::print(pros::E_TEXT_SMALL, 3, "MC2: %02d %06d", (uint32_t)chassis.cas.MC2.get_temperature(), chassis.cas.MC2.get_voltage());
      pros::screen::print(pros::E_TEXT_SMALL, 4, "MC3: %02d %06d", (uint32_t)chassis.cas.MC3.get_temperature(), chassis.cas.MC3.get_voltage());
      pros::screen::print(pros::E_TEXT_SMALL, 5, "MB1: %02d %06d", (uint32_t)chassis.bar.MB1.get_temperature(), chassis.bar.MB1.get_voltage());
      pros::screen::print(pros::E_TEXT_SMALL, 6, "MB2: %02d %06d", (uint32_t)chassis.bar.MB2.get_temperature(), chassis.bar.MB2.get_voltage());
      pros::screen::print(pros::E_TEXT_SMALL, 7, "Drive C: %02d %02d %02d %02d", chassis.M1.get_temperature(), chassis.M2.get_temperature(), chassis.M3.get_temperature(), chassis.M4.get_temperature());
		  pros::screen::print(pros::E_TEXT_SMALL, 8, "Drive MV: %07d %07d %07d %07d", chassis.M1.get_voltage(), chassis.M2.get_voltage(), chassis.M3.get_voltage(), chassis.M4.get_voltage());
		  pros::screen::print(pros::E_TEXT_SMALL, 9, "TarA barA: %05.2f %09.2f", chassis.bar.pid.target, chassis.bar.getAngle());
      pros::screen::print(pros::E_TEXT_SMALL, 10,"casMV Ext: %09.2f %05.2f", 0, ext); // fix cas mv
      pros::screen::print(pros::E_TEXT_SMALL, 11,"Dist: %07.2f %07.2f %07.2f %07.2f", D1.get_distance()/25.4, D2.get_distance()/25.4, D3.get_distance()/25.4, D4.get_distance()/25.4);

      pros::delay(100);
    }
  }
}