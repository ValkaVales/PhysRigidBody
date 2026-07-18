#pragma once

#include <zygo/core/types.h>

using namespace zygo;


const Real MOTOR0_MAX_VELOCITY_DEG_S = 50;// 280.0f;
const Real MOTOR1_MAX_VELOCITY_DEG_S = 120;// 320.0f; // 120 - nominal, 420 - maximum (with max voltage, without load)
const Real MOTOR2_MAX_VELOCITY_DEG_S = 150;// 320.0f;

const Real MOTOR0_MAX_OUTPUT_TORQUE_NM = 20;// 10.0f;
const Real MOTOR1_MAX_OUTPUT_TORQUE_NM = 10;// 5.0f;
const Real MOTOR2_MAX_OUTPUT_TORQUE_NM = 10;// 5.0f;

const Real MIN_POS0 =  -108.0f;
const Real MAX_POS0 =   105.0f;

const Real MIN_POS1 = -90;// -60.0f;
const Real MAX_POS1 =   90.0f;

const Real MIN_POS2 = -135.0f;
const Real MAX_POS2 =  135.0f;

