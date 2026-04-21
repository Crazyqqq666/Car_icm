#ifndef __CAR_CONTROL_H
#define __CAR_CONTROL_H

#include "Hearfile.h"

#define COS_45_DEGREES (sqrt(2.0f) / 2.0f)
#define MAX_SPEED_RPM  500

extern _PID yaw_pid;
extern float yaw_rate_cmd;

typedef union {
    struct {
        float thr;
        float ail;
        float rud;
    };
    float axis[3];
} Axis3f;

void Car_Motor_init(void);
void Pos_Motor_init(void);
void yaw_pid_init(void);
void HeadingControl_Init(void);
void YawControl_Init(void);
void YawControl_SetInput(uint16_t vyaw_raw, uint32_t rx_tick_ms);
void YawControl_Update(float current_yaw, float dt, uint32_t now_ms);
float YawControl_GetCompensation(void);
float *World_Kinematic_Analysis(Axis3f V);
void MotorControl_Update(Axis3f speede);
void MotorControl_PositionUpdate(Axis3f speede);

#endif
