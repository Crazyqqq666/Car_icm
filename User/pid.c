#include "pid.h"

/**
 * @brief  PID内部初始化
 * @pid                 PID结构体
 * @p                   P系数
 * @i                   I系数
 * @d                   D系数
 * @Integrate_max     积分限幅
 * @outmax            最大输出值
 * @outmin            最小输出值
 */
void PID_Init(_PID *pid, float p, float i, float d, float Integrate_max, float outmax, float outmin)
{
    pid->kp            = p;
    pid->ki            = i;
    pid->kd            = d;
    pid->integrate_max = Integrate_max;
    pid->out_max       = outmax;
    pid->out_min       = outmin;

    pid->Derror      = 0;
    pid->DDerror     = 0;
    pid->last_Derror = 0;
    pid->integrate   = 0;
    pid->last_error  = 0;
}

/**
 * @brief  数据取反
 * @param  无
 * @retval 无
 */
static float abs_limit(float *a, float *ABS_MAX)
{
    if (*a > *ABS_MAX)
        *a = *ABS_MAX;

    if (*a < -*ABS_MAX)
        *a = -*ABS_MAX;
    return *a;
}

/**
 * @brief  计算位置PID输出
 * @param  无
 * @retval 无
 * @pid                 PID结构体
 * @ideal_set_value     期望值
 * @reality_now_value   实际值
 *返回值: 无
 */
float PID_Compute_Position(_PID *pid, const float set_value, const float now_value, float Dt)
{
    float output;

    if ((set_value - now_value) == pid->last_error)
        return pid->last_output;

    // 误差 = 期望值 - 现实值
    pid->error = set_value - now_value;

    // 误差积分
    pid->integrate += pid->error * Dt;

    // 积分限幅
    abs_limit(&pid->integrate, &pid->integrate_max);

    // 微分
    pid->Derror = (pid->error - pid->last_error) / Dt;

    output = (pid->kp * pid->error) + (pid->ki * pid->integrate) + (pid->kd * pid->Derror);

    if (output > pid->out_max) output = pid->out_max;
    if (output < pid->out_min) output = pid->out_min;

    pid->last_output = output;     // 方便观察变量
    pid->last_error  = pid->error; // 更新误差
    return output;
}

/**
 * @brief  计算增量PID输出
 * @pid              PID结构体
 * @ideal_set_value      期望值
 * @reality_now_value   实际值
 *返回值: 无
 */
float PID_Compute_Increm(_PID *pid, float set_value, const float now_value)
{
    float output;
    float Error_I;

    pid->error   = set_value - now_value;          //	误差 = 期望值 - 现实值
    pid->Derror  = pid->error - pid->last_error;   //	误差变化量 = 这一次误差 - 上一次误差
    pid->DDerror = pid->Derror - pid->last_Derror; //  误差变化量的变化量 = 上一次误差变化量 - 这一次误差变化量

    Error_I = pid->ki * pid->error;

    output = (pid->kp * pid->Derror) +
             abs_limit(&Error_I, &pid->integrate_max) +
             (pid->kd * pid->DDerror) +
             pid->last_output;

    if (output > pid->out_max) output = pid->out_max;
    if (output < pid->out_min) output = pid->out_min;

    pid->last_output = output;
    pid->last_error  = pid->error;
    pid->last_Derror = pid->Derror;

    return output;
}

/**
 * @brief  YAW限制
 * @param  void
 * @retval void
 */
float yaw_clamp(float control_yaw_error)
{
    for (int i = 0; i < 20; i++) {
        if (control_yaw_error > 180.0f) {
            control_yaw_error -= 360.0f;
        } else if (control_yaw_error < -180.0f) {
            control_yaw_error += 360.0f;
        } else {
            break;
        }
    }

    return control_yaw_error;
}

/**
 * @brief  YAW轴转角计算
 * @param  void
 * @retval void
 * @control_yaw 目标偏航角
 * @now_yaw 当前偏航角 
 */
float yaw_pid_updata(_PID *pid, float control_yaw, float now_yaw, float Dtime)
{
    float control_yaw_error = control_yaw - now_yaw;

    if (control_yaw_error > 180.0f) {
        control_yaw_error -= 360.0f;
    }
    if (control_yaw_error < -180.0f) {
        control_yaw_error += 360.0f;
    }

    return PID_Compute_Position(pid, control_yaw_error, 0, Dtime);
}

/**
 * @brief  PID积分清零
 * @param  无
 * @retval 无
 */
void PID_Reset(_PID *PID)
{
    // 复位误差
    PID->error = 0;

    // 复位上一次误差
    PID->last_error = 0;

    // 复位积分
    PID->integrate = 0;

    // 复位微分
    PID->Derror = 0;

    PID->DDerror     = 0;
    PID->last_Derror = 0;
    PID->last_output = 0;
}

void PID_SetOutClamp(_PID *hpid, float max, float min)
{
    hpid->out_max = max;
    hpid->out_min = min;
}

/**************************************** Luochaoshun ***************************************/
