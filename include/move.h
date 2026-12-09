#pragma once

#include "main.h"

namespace Move {

    void driveDistance(
        double distance,
        double heading,
        int timeout = 3000
    );

    void strafeDistance(
        double distance,
        double heading,
        int timeout = 3000
    );

    void turnToHeading(
        double heading,
        int timeout = 2000
    );

    void turnToPoint(
        double x,
        double y,
        int timeout = 2000
    );

    void moveToPoint(
        double x,
        double y,
        int timeout = 4000,
        double maxSpeed = 127
    );

    void moveToPose(
        double x,
        double y,
        double heading,
        int timeout = 4000,
        double maxSpeed = 127
    );

}