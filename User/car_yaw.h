#ifndef __CAR_YAW_H
#define __CAR_YAW_H

#include "Hearfile.h"


typedef struct {
    float setpoint;     // 目标航向角（度）
    float input;        // 当前航向角（度）
    uint32_t last_time; // 上次计算时间戳（ms）
} Car_Yaw;

#endif
