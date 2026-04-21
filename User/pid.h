#ifndef __PID_H__
#define __PID_H__

/*---PID结构体---*/
typedef struct
{
    float kp;            //< P
    float ki;            //< I
    float kd;            //< D
    float out_max;       //< 输出最大值
    float out_min;       //< 输出最小值
    float last_output;   //< 上一次输出值
    float error;         //< 误差
    float last_error;    //< 上次误差
    float integrate;     //< 误差积分
    float integrate_max; //< 积分最大值
    float Derror;        //< 误差微分
    float last_Derror;   //< 上一次的误差微分
    float DDerror;       //< 误差微分的微分
} _PID;

typedef struct
{
    _PID A;
    _PID B;
    _PID C;
    _PID D;
} _PID_Motor; // 底盘电机速度环调用

typedef struct
{
    _PID A;
    _PID B;
    _PID C;
    _PID D;
} _PID_Pos_Motor; // 底盘电机位置环调用

typedef struct
{
    _PID A;
    _PID B;
    _PID C;
    _PID D;
} _PID_YAW; //

#include "main.h"

void PID_Init(_PID *pid, float p, float i, float d, float Integrate_max, float outmax, float outmin);
float PID_Compute_Position(_PID *pid, const float set_value, const float now_value, float Dt);
float PID_Compute_Increm(_PID *pid, const float set_value, const float now_value);

float yaw_pid_updata(_PID *pid, float control_yaw, float now_yaw, float Dtime);
void PID_Reset(_PID *PID);
void PID_SetOutClamp(_PID *hpid, float max, float min);
float yaw_clamp( float control_yaw_error);

#endif

/**************************************** Luochaoshun ***************************************/
