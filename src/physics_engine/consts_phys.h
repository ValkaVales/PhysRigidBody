#pragma once

#include <common/common_funcs.h>


const double PHYS_EPSILON = 1e-15;
const double MIN_ERROR    = 1e-12;

const double MIN_ERROR_FOR_J                = 1e-4; // 2e-4
const double MIN_ERROR_FOR_ANGULAR_IMPULSE  = 1e-4;
const double MIN_MOTOR_IMPULSE              = 1e-5;
const double MIN_ERROR_FOR_IMPULSE          = 1e-5;


const double POSITION_BETA  = 0.7;// 0.8;//0.008     // коррекция позиции точки
const double ANGULAR_BETA   = 0.2;     // коррекция оси
const double SOFTNESS       = 0.0;// 1e-12;//1e-8;
const double MAX_IMPULSE    = 1e9;// 1e5;      // защита от взрыва

const double MAX_BIAS_SPEED = 0.5;       // м/с, защита


const double POSITION_LINEAR_SLOP  = 1e-6;          // 0.001 мм
const double POSITION_ANGULAR_SLOP = DEG2RAD(0.01); // примерно 0.01 градуса

const double POSITION_ACTIVATION_ERROR = 5e-4; // 0.5 мм
const double POSITION_SOLVER_BETA = 0.2;
const double MAX_POSITION_LINEAR_CORRECTION  = 0.001;      // не больше 1 мм за одну correction
const double MAX_POSITION_ANGULAR_CORRECTION = DEG2RAD(5);

