#include "drive.h"
#include "odom.h"
#include "pid.h"

extern pros::Optical color;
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
    M1.move_voltage(mv1);
    M2.move_voltage(mv2);
    M3.move_voltage(mv3);
    M4.move_voltage(mv4);
  }

  uint8_t getColor() {
    pros::c::optical_rgb_s_t rgb = color.get_rgb();
    double sum = rgb.red + rgb.green + rgb.blue;
    double r = rgb.red / sum;
    double g = rgb.green / sum;
    double b = rgb.blue / sum;
    if (b > 0.4) {
      // blue
      return COLOR_B;
    } else if (r > 0.4) {
      if (g > 0.3) {
        // yellow
        return COLOR_Y;
      } else {
        // red
        return COLOR_R;
      }
    } else {
      // none
      return COLOR_N;
    }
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
      if (bar.target == -90) {bar.kp = 150;}
      else {bar.kp = 35;}

      double angle = getBar();
      if (tarAngle != bar.target) {bar.firstPass = true;}
      bar.setTarget(tarAngle);
      double bMv = bar.update(pros::millis(), angle).out;
      double kG = 1500;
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
    PID cas(0, 2400, 100, 000, false);
    cas.setIntegral(0, 1500);
    cas.setExit(1200, 0.25, 0, 100, 0);
    while (true) {
      if (lastCon) {
        if (casT > 0) {casT -= 10;pros::delay(10);continue;}
        casT = 0;
        if (tarEx != cas.target) {
          cas.firstPass = true;
          cas.firstTime = true;
          cas.target = tarEx;
          cas.atTarget = false;
        }
        if (cas.atTarget && !hold) {
          casMV = 0;
          pros::delay(10);
          continue;
        }
        casMV = cas.update(pros::millis(), getCas()).out;
      } else {
        if (casMV > 1e-6) {
          MC1.set_current_limit(2500);
          MC2.set_current_limit(2500);
        } else if (casMV < -1e-6) {
          MC1.set_current_limit(1500);
          MC2.set_current_limit(1500);
        } else {
          MC1.set_current_limit(2500);
          MC2.set_current_limit(2500);
        }
      }
      MC1.move_voltage(casMV);
      MC2.move_voltage(casMV);
      if (casMV > 1e-6) {MC3.move_voltage(casMV);}
      lastEx = getCas();
      pros::delay(10);
    }
  }

  double getCas() {return (Drive::MC1.get_position()+Drive::MC2.get_position())/2.0*0.25*8;}
  void setCas(double ext) {
    lastCon = true;
    tarEx = ext + lastEx;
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
    std::array<double, 4> mvs2 = {vgetq_lane_f32(mvs, 0), vgetq_lane_f32(mvs, 1), vgetq_lane_f32(mvs, 2), vgetq_lane_f32(mvs, 3)};
    std::array<double, 4> diffs = {
      mvs2[0]-prevMVs[0],
      mvs2[1]-prevMVs[1],
      mvs2[2]-prevMVs[2],
      mvs2[3]-prevMVs[3]};

    constexpr double max_accel_step = 500.0;

    for (std::size_t i = 0; i < mvs2.size(); i++) {
      const double previous = prevMVs[i];
      const double target = mvs2[i];

      const bool reversing = (previous < 0.0 && target > 0.0) || (previous > 0.0 && target < 0.0);

      if (reversing) {mvs2[i] = 0.0;
      } else if (std::abs(target) > std::abs(previous)) {
        const double increase = std::abs(target) - std::abs(previous);
        mvs2[i] = previous + std::copysign(std::min(increase, max_accel_step), target);
      }
    }

    mv(mvs2[0], mvs2[1], mvs2[2], mvs2[3]);
    prevMVs = mvs2;
  }

  uint8_t digital(uint8_t prev) {
    bool R1 = primary.get_digital(pros::E_CONTROLLER_DIGITAL_R1);
		bool R2 = primary.get_digital(pros::E_CONTROLLER_DIGITAL_R2);
		bool L1 = primary.get_digital(pros::E_CONTROLLER_DIGITAL_L1);
		bool L2 = primary.get_digital(pros::E_CONTROLLER_DIGITAL_L2);
		bool B2 = primary.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT);
		bool Y = primary.get_digital(pros::E_CONTROLLER_DIGITAL_Y);
    bool pY = prev & 0b00000001;
		bool pB2 = prev & 0b00000010;
		bool pL1 = prev & 0b00000100;

    double ang = -395;
    //-395
    //-90
    //410

		if (R1 && !R2) {
			lastCon = false;
      mvCas(12000);
		} else if (R2 && !R1) {
			lastCon = false;
      mvCas(-8000);
		} else if (L2) {
			lastCon = false;
			MC3.set_current_limit(2500);
			MC3.move_voltage(-12000);
		} else {
			mvCas(0);
      MC3.move_voltage(0);
		}

    // clawB false -> scoring pos
    // clawB true -> intake pos
    if (Y && !pY) {
      if (clawB) {
        claw.set_value(false); // open
        clawV = false;
        clawT = 250;
        casT = 250;
        setCas(2);
        setBar(-410);
      } else {
        claw.set_value(true); // close
        clawV = true;
        clawT = 250;
        casT = 250;
        setBar(410);
      }
      clawB = !clawB;
    }

    if (L1 && !pL1 && !clawB) {
      if (state == 0) {
        setBar(-90);
        state = 1;
      } else {
        setBar(-410);
        state = 0;
      }
    }

    if (B2 && !pB2) {
      if (clawB) {
        claw.set_value(!clawV); // toggle
        clawV = !clawV;
      } else {
        claw.set_value(!clawV); // open
        clawV = !clawV;
        casT = 250;
        setCas(3);
      }
    }

    prev = Y ? 0b00000001 : 0;
		prev |= B2 ? 0b00000010 : 0;
    prev |= L1 ? 0b00000100 : 0;
    return prev;
  }
}
