#include "car_yaw.h"

Car_Yaw PID_caryaw=
{
    .setpoint = 0.0f,    // 目标航向角（度）
    .input = 0.0f,        // 当前航向角（度）
    .last_time = 0// 上次计算时间戳（ms）
};
