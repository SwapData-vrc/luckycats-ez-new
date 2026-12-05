#pragma once

#include "EZ-Template/api.hpp"
#include "api.h"

extern Drive chassis;

// Your motors, sensors, etc. should go here.  Below are examples
inline pros::MotorGroup lift({19, -20});
inline pros::Motor toggle(-18);
inline pros::Motor claw(-7);
inline ez::Piston flipper('B');
inline ez::Piston PtO('C');
// inline pros::Motor intake(1);
// inline pros::adi::DigitalIn limit_switch('A');