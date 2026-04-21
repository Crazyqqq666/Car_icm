#include "car_control.h"

#define YAW_CENTER_VALUE 100.0f
#define YAW_DEADBAND     5.0f
#define YAW_TIMEOUT_MS   80U
#define YAW_MAX_OFFSET   90.0f

_PID_Motor Car_PID;
_PID_Pos_Motor Pos_PID;
_PID yaw_pid;

float yaw_rate_cmd = 0.0f;

/* 右摇杆继续控制角速度，松杆后再锁定当前朝向。 */
static uint8_t is_yaw_locked    = 0;
static uint8_t yaw_input_active = 0;
static uint16_t yaw_input_raw   = 100;
static uint32_t last_yaw_rx_tick = 0;
static float target_yaw         = 0.0f;
static float yaw_offset_deg     = 0.0f;

static float clampf(float value, float min_value, float max_value)
{
    if (value > max_value) {
        return max_value;
    }
    if (value < min_value) {
        return min_value;
    }
    return value;
}

static float wrap_yaw_deg(float yaw)
{
    while (yaw > 180.0f) {
        yaw -= 360.0f;
    }
    while (yaw < -180.0f) {
        yaw += 360.0f;
    }
    return yaw;
}

void Car_Motor_init(void)
{
    PID_Init(&Car_PID.A, 0.53f, 0.12f, 0.0f, PWM_MAX / 2, PWM_MAX, -PWM_MAX);
    PID_Init(&Car_PID.B, 0.53f, 0.12f, 0.0f, PWM_MAX / 2, PWM_MAX, -PWM_MAX);
    PID_Init(&Car_PID.C, 0.53f, 0.12f, 0.0f, PWM_MAX / 2, PWM_MAX, -PWM_MAX);
    PID_Init(&Car_PID.D, 0.53f, 0.12f, 0.0f, PWM_MAX / 2, PWM_MAX, -PWM_MAX);
}

void YawControl_Init(void)
{
    PID_Init(&yaw_pid, 0.3f, 0.02f, 0.1f, 15.0f, 30.0f, -30.0f);
    yaw_input_raw = (uint16_t)YAW_CENTER_VALUE;
    last_yaw_rx_tick = 0;
    is_yaw_locked = 0;
    yaw_input_active = 0;
    target_yaw = 0.0f;
    yaw_offset_deg = 0.0f;
    yaw_rate_cmd = 0.0f;
    PID_Reset(&yaw_pid);
}

void yaw_pid_init(void)
{
    YawControl_Init();
}

void HeadingControl_Init(void)
{
    YawControl_Init();
}

void PID_ClearIntegral(_PID *pid)
{
    pid->integrate = 0;
    pid->last_error = 0;
    pid->last_Derror = 0;
}

void PID_ClearAllIntegrals(void)
{
    PID_ClearIntegral(&Car_PID.A);
    PID_ClearIntegral(&Car_PID.B);
    PID_ClearIntegral(&Car_PID.C);
    PID_ClearIntegral(&Car_PID.D);
}

void YawControl_SetInput(uint16_t vyaw_raw, uint32_t rx_tick_ms)
{
    yaw_input_raw = vyaw_raw;
    last_yaw_rx_tick = rx_tick_ms;
}

void YawControl_Update(float current_yaw, float dt, uint32_t now_ms)
{
    float yaw_norm;
    uint8_t input_active;
    uint8_t timed_out;

    /* 蓝牙数据超时后按“松杆”处理，避免沿用旧输入持续转向。 */
    timed_out = ((now_ms - last_yaw_rx_tick) > YAW_TIMEOUT_MS) ? 1U : 0U;
    /* 这里只保留方向判断，真正的角速度由 Task_1ms 写入 Vspeeds.rud。 */
    yaw_norm = (YAW_CENTER_VALUE - (float)yaw_input_raw) / YAW_CENTER_VALUE;
    yaw_norm = clampf(yaw_norm, -1.0f, 1.0f);
    yaw_offset_deg = yaw_norm * YAW_MAX_OFFSET;
    input_active = (!timed_out && (fabsf((float)yaw_input_raw - YAW_CENTER_VALUE) > YAW_DEADBAND)) ? 1U : 0U;

    if (input_active) {
        /* 有右摇杆输入时完全按手动角速度旋转，不做锁头纠偏。 */
        if (!yaw_input_active) {
            PID_Reset(&yaw_pid);
        }
        yaw_input_active = 1;
        is_yaw_locked = 0;
        yaw_rate_cmd = 0.0f;
        return;
    }

    yaw_input_active = 0;
    yaw_offset_deg = 0.0f;

    /* 松杆瞬间把当前真实朝向锁成新目标，后续保持这个方向。 */
    if (!is_yaw_locked) {
        target_yaw = current_yaw;
        is_yaw_locked = 1;
        yaw_rate_cmd = 0.0f;
        PID_Reset(&yaw_pid);
        return;
    }

    yaw_rate_cmd = yaw_pid_updata(&yaw_pid, target_yaw, current_yaw, dt);
}

float YawControl_GetCompensation(void)
{
    return yaw_rate_cmd;
}

float *World_Kinematic_Analysis(Axis3f V)
{
    static float motor[4];
    float thr_pwm;
    float ail_pwm;
    float rud_pwm;
    int i;

    thr_pwm = V.thr * PWM_MAX / MAX_SPEED_RPM;
    ail_pwm = V.ail * PWM_MAX / MAX_SPEED_RPM;
    /* 手动平移量和航向保持补偿量在这里汇总到旋转通道。 */
    rud_pwm = (V.rud + YawControl_GetCompensation()) * PWM_MAX / MAX_SPEED_RPM;

    motor[MOTOR_A] = (COS_45_DEGREES * thr_pwm) - (COS_45_DEGREES * ail_pwm) - rud_pwm;
    motor[MOTOR_B] = (COS_45_DEGREES * thr_pwm) + (COS_45_DEGREES * ail_pwm) + rud_pwm;
    motor[MOTOR_C] = (COS_45_DEGREES * thr_pwm) - (COS_45_DEGREES * ail_pwm) + rud_pwm;
    motor[MOTOR_D] = (COS_45_DEGREES * thr_pwm) + (COS_45_DEGREES * ail_pwm) - rud_pwm;

    for (i = 0; i < 4; i++) {
        if (motor[i] > PWM_MAX) {
            motor[i] = PWM_MAX;
        }
        if (motor[i] < -PWM_MAX) {
            motor[i] = -PWM_MAX;
        }
    }

    return motor;
}

int16_t pid_out_v[4];
int16_t pid_pos_v[4];
int16_t TES = 0;

void MotorControl_Update(Axis3f speede)
{
    float *set_motor;

    Encoder_UpdateSpeed();
    set_motor = World_Kinematic_Analysis(speede);

    pid_out_v[MOTOR_A] = PID_Compute_Increm(&Car_PID.A, set_motor[MOTOR_A], Encoder_GetSpeed(MOTOR_A) * PWM_MAX / MAX_SPEED_RPM);
    pid_out_v[MOTOR_B] = PID_Compute_Increm(&Car_PID.B, set_motor[MOTOR_B], Encoder_GetSpeed(MOTOR_B) * PWM_MAX / MAX_SPEED_RPM);
    pid_out_v[MOTOR_C] = PID_Compute_Increm(&Car_PID.C, set_motor[MOTOR_C], Encoder_GetSpeed(MOTOR_C) * PWM_MAX / MAX_SPEED_RPM);
    pid_out_v[MOTOR_D] = PID_Compute_Increm(&Car_PID.D, set_motor[MOTOR_D], Encoder_GetSpeed(MOTOR_D) * PWM_MAX / MAX_SPEED_RPM);

    Motor_SetPWM(MOTOR_A, pid_out_v[MOTOR_A]);
    Motor_SetPWM(MOTOR_B, pid_out_v[MOTOR_B]);
    Motor_SetPWM(MOTOR_C, pid_out_v[MOTOR_C]);
    Motor_SetPWM(MOTOR_D, pid_out_v[MOTOR_D]);
}
