#pragma once

#include "EZ-Template/api.hpp"
#include "api.h"

extern Drive chassis;

// Your motors, sensors, etc. should go here.  Below are examples
inline pros::MotorGroup lift({19, -20});
//inline pros::Motor toggle(-18);
//inline pros::Motor claw(-7);



//inline ez::Piston flipper('B');
//inline ez::Piston PtO('C');
// inline pros::Motor intake(1);
// inline pros::adi::DigitalIn limit_switch('A');


inline ez::Piston Claw('B');


inline ez::Piston LeftToggle('C');
inline ez::Piston RightToggle('D');


inline pros::Distance ClawDist(7);
inline pros::Distance ToggleDist(8);

inline bool claw_open = false;
inline bool left_toggle_on = false;
inline bool right_toggle_on = false;

inline pros::Motor Flipper(4);