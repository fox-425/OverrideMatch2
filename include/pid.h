#pragma once

class PID {

public:

    double kP = 0;
    double kI = 0;
    double kD = 0;

    double integral = 0;
    double prevError = 0;

    double integralLimit = 1000;

    PID(
        double p = 0,
        double i = 0,
        double d = 0
    );

    double compute(double error);

    void reset();

};