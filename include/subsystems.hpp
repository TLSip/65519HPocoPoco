#pragma once

#include "EZ-Template/api.hpp"
#include "api.h"

using namespace pros;

extern Drive chassis;

// Thêm từ khóa "inline" trước tất cả motor, cảm biến, khí nén khai báo ở file .hpp
inline MotorGroup cascade({1, -10}, MotorGearset::blue);
inline Motor DR2B(-2, MotorGearset::red);
inline MotorGroup toggle({-13,16}, MotorGearset::green);
inline Distance claw_sensor(3);
inline Optical toggle_sensor(4);
inline adi::Pneumatics claw('H', false);
inline adi::Pneumatics block('G', false);