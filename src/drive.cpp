#include "drive.h"
#include "odom.h"
#include "pid.h"

extern pros::Distance D3;

namespace Drive {
  void brake() {
    M1.brake();
    M2.brake();
    M3.brake();
    M4.brake();
  }
  void brake(pros::motor_brake_mode_e_t mode) {
    pros::MotorBrake prev = M1.get_brake_mode();
    setBrakeMode(mode);
    brake();
    setBrakeMode(prev);
  }
  void setBrakeMode(pros::motor_brake_mode_e_t mode) {
    M1.set_brake_mode(mode);
    M2.set_brake_mode(mode);
    M3.set_brake_mode(mode);
    M4.set_brake_mode(mode);
  }
  void setBrakeMode(pros::MotorBrake mode) {
    M1.set_brake_mode(mode);
    M2.set_brake_mode(mode);
    M3.set_brake_mode(mode);
    M4.set_brake_mode(mode);
  }

  void mv(float mv1, float mv2, float mv3, float mv4) {
		pros::screen::print(pros::E_TEXT_SMALL, 7, "%07d %07d %07d %07d", (uint32_t)mv1, (uint32_t)mv2, (uint32_t)mv3, (uint32_t)mv4);
    M1.move_voltage(mv1);
    M2.move_voltage(mv2);
    M3.move_voltage(mv3);
    M4.move_voltage(mv4);
  }

  void initBar() {
    MB1.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);
    MB2.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);
    MB1.tare_position();
    MB2.tare_position();
    PID bar(0, 35, 0.0, 50, false);
    bar.setIntegral(0, 1500);
    bar.setExit(0, 0, 0, 0, 0);
    bar.firstPass = false;
    while (true) {
      if (clawT > 0) {clawT -= 10;pros::delay(10);continue;}
      clawT = 0;

      double angle = getBar();
      if (tarAngle != bar.target) {bar.firstPass = true;}
      bar.setTarget(tarAngle);
      double bMv = bar.update(pros::millis(), angle).out;
		  pros::screen::print(pros::E_TEXT_SMALL, 8, "%05.2f %09.2f %05.2f", tarAngle, bMv, angle);
      double kG = 1250;
      double gV = kG * std::sin(angle/3 * M_PI / 180.0);
      bMv -= gV;

      mvBar(bMv);
      pros::delay(10);
    }
  }

  double getBar() {return (double)(MB1.get_position()+MB2.get_position()) / 2.0 - 440;}
  void setBar(double angle) {tarAngle = angle;};
  void mvBar(double mv) {MB1.move_voltage(mv);MB2.move_voltage(mv);}

  void initCas() {
    PID cas(0, 2400, 0, 2400, false);
    cas.setIntegral(0, 1500);
    while (true) {
      if (lastCon) {
        if (tarEx != cas.target) {
          cas.firstPass = true;
          cas.firstTime = true;
          cas.target = tarEx;
        }
        casMV = cas.update(pros::millis(), getCas()).out;
		    pros::screen::print(pros::E_TEXT_SMALL, 9, "%09.2f", casMV);
      } else {
        if (casMV > 1e-6) {
          MC1.set_current_limit(2500);
          MC2.set_current_limit(2500);
          MC3.set_current_limit(2500);
        } else if (casMV < -1e-6){
          MC1.set_current_limit(1500);
          MC2.set_current_limit(1500);
          MC3.set_current_limit(1500);
        } else {
          MC1.brake();
          MC2.brake();
          MC3.brake();
        }
      }
      MC1.move_voltage(casMV);
      MC2.move_voltage(casMV);
      MC3.move_voltage(casMV);
      pros::delay(10);
    }
  }

  double getCas() {return (Drive::MC1.get_position()+Drive::MC2.get_position())/2.0*0.25*8;}
  void setCas(double ext) {
    lastCon = true;
    tarEx = ext;
  }
  void mvCas(double mv) {casMV = mv;}

  void analog(bool fieldCentric) {
    std::array<float,3> dir = {
      (float)primary.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y),
      (float)primary.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_X),
      (float)primary.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X)
    };
    float temp[] = {dir[0] + dir[1] + dir[2],
                    dir[0] - dir[1] - dir[2],
                    dir[0] + dir[1] - dir[2],
                    dir[0] - dir[1] + dir[2]};

    // not yet
    if (fieldCentric) {}

    float32x4_t mvs = vld1q_f32(temp);
    float32x4_t absMvs = vabsq_f32(mvs);
    
    float32x2_t max_pairs = vmax_f32(vget_low_f32(absMvs), vget_high_f32(absMvs));
    float maxVal = std::max(vget_lane_f32(max_pairs, 0), vget_lane_f32(max_pairs, 1));
    if (maxVal > 127.0) {mvs = vmulq_n_f32(mvs, 127.0 / maxVal);}
    mvs = vmulq_n_f32(mvs, 12000.0 / 127.0);


    mv(vgetq_lane_f32(mvs, 0), vgetq_lane_f32(mvs, 1), vgetq_lane_f32(mvs, 2), vgetq_lane_f32(mvs, 3));
  }

  uint8_t digital(uint8_t prev) {
    bool R1 = primary.get_digital(pros::E_CONTROLLER_DIGITAL_R1);
		bool R2 = primary.get_digital(pros::E_CONTROLLER_DIGITAL_R2);
		bool L1 = primary.get_digital(pros::E_CONTROLLER_DIGITAL_L1);
		bool B2 = primary.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT);
		bool Y = primary.get_digital(pros::E_CONTROLLER_DIGITAL_Y);
    bool pY = prev & 0b00000001;

		if (R1 && !R2) {
			lastCon = false;
      mvCas(12000);
		} else if (R2 && !R1) {
			lastCon = false;
      mvCas(-12000);
		} else if (L1) {
			lastCon = false;
			MC3.set_current_limit(2500);
			MC3.move_voltage(-12000);
		} else {
			mvCas(0);
		}

    if (Y && !pY) {
      if (clawB) {
        claw.set_value(true);
        // clawT = 0;
        setCas(0);
        setBar(395);
      } else {
        claw.set_value(false);
        clawT = 250;
        setCas(2);
        setBar(-410);
      }
      clawB = !clawB;
    }

    if (B2 && (D3.get_distance() < 20)) {
      claw.set_value(false);
      clawT = 250;
      setCas(2);
      setBar(-410);
    }

    prev = Y ? 0b00000001 : 0;
    return prev;
  }
}