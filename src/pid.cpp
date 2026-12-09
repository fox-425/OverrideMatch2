#include "pid.h"

PID::PID(
    double p,
    double i,
    double d
) {
    kP = p;
    kI = i;
    kD = d;
}

double PID::compute(double error) {

    integral += error;

    if (integral > integralLimit)
        integral = integralLimit;

    if (integral < -integralLimit)
        integral = -integralLimit;

    double derivative = error - prevError;

    prevError = error;

    return
        kP * error +
        kI * integral +
        kD * derivative;
}

void PID::reset() {
    integral = 0;
    prevError = 0;
}