#include "move.h"
#include "drive.h"
#include "odom.h"
#include "pid.h"

namespace Move {

    static double clamp(
        double value,
        double minimum,
        double maximum
    ) {
        return std::max(
            minimum,
            std::min(maximum, value)
        );
    }

    static double wrap180(double angle) {

        while (angle > 180)
            angle -= 360;

        while (angle < -180)
            angle += 360;

        return angle;
    }

    static void slew(
        double& output,
        double target
    ) {

        if (target > output + MOVE_SLEW)
            output += MOVE_SLEW;

        else if (target < output - MOVE_SLEW)
            output -= MOVE_SLEW;

        else
            output = target;
    }

    static void fieldToRobot(
        double fieldX,
        double fieldY,
        double heading,
        double& robotX,
        double& robotY
    ) {

        double angle = heading * M_PI / 180.0;

        robotX =
            fieldX * cos(angle) -
            fieldY * sin(angle);

        robotY =
            fieldX * sin(angle) +
            fieldY * cos(angle);
    }

    void turnToHeading(
        double target,
        int timeout
    ) {

        PID pid(TURN_KP, TURN_KI, TURN_KD);

        uint32_t start = pros::millis();

        int settled = 0;

        while (
            pros::millis() - start < timeout
        ) {

            double heading =
                Odom::getPose().theta;

            double error =
                wrap180(target - heading);

            double output =
                clamp(pid.compute(error), -100, 100);

            Drive::set(0, 0, output);

            if (fabs(error) < TURN_TOLERANCE) {
                settled++;
            } else {
                settled = 0;
            }

            if (settled >= 8)
                break;

            pros::delay(MOVE_LOOP_DELAY);
        }

        Drive::stop();
    }

    void turnToPoint(
        double x,
        double y,
        int timeout
    ) {

        light::Pose pose = Odom::getPose();

        double dx = x - pose.x;
        double dy = y - pose.y;

        // Heading zero points along +Y.
        double target =
            atan2(-dx, dy) * 180.0 / M_PI;

        turnToHeading(target, timeout);
    }

    void moveToPoint(
        double targetX,
        double targetY,
        int timeout,
        double maxSpeed
    ) {

        moveToPose(
            targetX,
            targetY,
            Odom::getPose().theta,
            timeout,
            maxSpeed
        );
    }

    void moveToPose(
        double targetX,
        double targetY,
        double targetHeading,
        int timeout,
        double maxSpeed
    ) {

        PID xPID(MOVE_KP, MOVE_KI, MOVE_KD);
        PID yPID(MOVE_KP, MOVE_KI, MOVE_KD);
        PID hPID(TURN_KP, TURN_KI, TURN_KD);

        uint32_t start = pros::millis();

        double outputX = 0;
        double outputY = 0;
        double outputH = 0;

        int settled = 0;

        while (
            pros::millis() - start < timeout
        ) {

            light::Pose pose =
                Odom::getPose();

            double errorX =
                targetX - pose.x;

            double errorY =
                targetY - pose.y;

            double errorH =
                wrap180(targetHeading - pose.theta);

            double fieldX =
                clamp(
                    xPID.compute(errorX),
                    -maxSpeed,
                    maxSpeed
                );

            double fieldY =
                clamp(
                    yPID.compute(errorY),
                    -maxSpeed,
                    maxSpeed
                );

            double robotX;
            double robotY;

            fieldToRobot(
                fieldX,
                fieldY,
                pose.theta,
                robotX,
                robotY
            );

            double rotation =
                clamp(
                    hPID.compute(errorH),
                    -100,
                    100
                );

            slew(outputX, robotX);
            slew(outputY, robotY);
            slew(outputH, rotation);

            Drive::set(
                outputY,
                outputX,
                outputH
            );

            double distance =
                sqrt(
                    errorX * errorX +
                    errorY * errorY
                );

            if (
                distance < MOVE_TOLERANCE &&
                fabs(errorH) < TURN_TOLERANCE
            ) {
                settled++;
            } else {
                settled = 0;
            }

            if (settled >= 8)
                break;

            pros::delay(MOVE_LOOP_DELAY);
        }

        Drive::stop();
    }

    void driveDistance(
        double distance,
        double heading,
        int timeout
    ) {

        double angle =
            heading * M_PI / 180.0;

        light::Pose start =
            Odom::getPose();

        double targetX =
            start.x + distance * sin(angle);

        double targetY =
            start.y + distance * cos(angle);

        moveToPose(
            targetX,
            targetY,
            heading,
            timeout
        );
    }

    void strafeDistance(
        double distance,
        double heading,
        int timeout
    ) {

        double angle =
            heading * M_PI / 180.0;

        light::Pose start =
            Odom::getPose();

        double targetX =
            start.x + distance * cos(angle);

        double targetY =
            start.y - distance * sin(angle);

        moveToPose(
            targetX,
            targetY,
            heading,
            timeout
        );
    }

}