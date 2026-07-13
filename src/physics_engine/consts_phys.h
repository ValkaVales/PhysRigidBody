#pragma once

#include <zygo/math/common/scalar.h>

using namespace zygo;


const double PHYS_EPSILON     = 1e-15;
const double PHYS_EPSILON_SQR = sqr( PHYS_EPSILON );
const double MIN_ERROR        = 1e-12;

const double MIN_ERROR_FOR_J                = 1e-4; // 2e-4
const double MIN_ERROR_FOR_ANGULAR_IMPULSE  = 1e-4;
const double MIN_MOTOR_IMPULSE              = 1e-5;
const double MIN_ERROR_FOR_IMPULSE          = 1e-5;

const double MIN_ERROR_FOR_COLLISION_IMPULSE  = 1e-3;
const double MIN_ERROR_FOR_FRICTION_IMPULSE   = 1e-3;


const double POSITION_BETA  = 0.37;//0.7;// 0.8;//0.008     // коррекция позиции точки
const double ANGULAR_BETA   = 0.2;//0.2;     // коррекция оси
const double SOFTNESS       = 0.0;// 1e-12;//1e-8;
const double MAX_IMPULSE    = 1e5;// 1e5;      // защита от взрыва

const double MAX_BIAS_SPEED       = 1;// 0.5;       // м/с, защита
const double MAX_AXIS_BIAS_SPEED  = 5.0; // rad/s


const double POSITION_LINEAR_SLOP  = 1e-5;          // 0.01 мм
const double POSITION_ANGULAR_SLOP = DEG2RAD(0.05); // примерно 0.05 градуса

const double POSITION_ACTIVATION_ERROR = 5e-4; // 0.5 мм
const double POSITION_SOLVER_BETA = 0.2;
const double MAX_POSITION_LINEAR_CORRECTION  = 0.001;      // не больше 1 мм за одну correction
const double MAX_POSITION_ANGULAR_CORRECTION = DEG2RAD(5);


const double GRAVITY_CONST = 0.0f;// 9.81;

// Параметры контактного solver-а (в стиле consts_phys.h).
const double CONTACT_MARGIN         = 1e-4; // 0.1 мм
const double CONTACT_BAUMGARTE_BETA = 0.2;  // доля проникновения, убираемая за подшаг
const double CONTACT_SLOP           = 1e-4; // допустимое проникновение, ~0.1 мм
const double MAX_CONTACT_BIAS_SPEED = 1.0;  // м/с, ограничение скорости выталкивания

const double CONTACT_POSITION_BETA = 0.2;
const double CONTACT_POSITION_SLOP = 1e-4; // 0.1 мм
const double MAX_CONTACT_POSITION_CORRECTION = 0.005; // 5 мм за итерацию
const double MIN_CONTACT_POSITION_CORRECTION = 1e-5;

const double RESTITUTION_VELOCITY_THRESHOLD = 0.1; // м/с, ограничение "скорости вдавливания в землю", на которую мы реагируем (чтобы исключить дрожание).

