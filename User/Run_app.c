#include "Run_app.h"

#define MAX_TASKS 7
#define YAW_CENTER_VALUE 100.0f
#define YAW_DEADBAND     5.0f
#define YAW_TIMEOUT_MS   80U
#define MANUAL_RUD_MAX   90.0f
static task_control_block_t task_list[MAX_TASKS];
static uint8_t task_count = 0;

extern uint32_t sys_ticks;

int16_t V_thr = 0;
int16_t V_ail = 0;
int16_t V_rud = 0;
extern Axis3f Vspeeds;
extern uint16_t Vx;
extern uint16_t Vy;
extern uint16_t Vyaw;
extern ICM20602 MM;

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

void Task_1ms(void)
{
    float yaw_norm;
    uint8_t yaw_timed_out;

    /* 左摇杆继续负责平移，右摇杆原始值交给 yaw 控制模块单独处理。 */
    if (Vx == 100) {
        V_ail = 0;
    } else if (Vx > 1 && Vx < 200) {
        V_ail = (int16_t)((int32_t)Vx - 100);
        V_ail *= 3;
    }

    if (Vy == 100) {
        V_thr = 0;
    } else if (Vy > 1 && Vy < 200) {
        V_thr = (int16_t)((int32_t)Vy - 100);
        V_thr *= 3;
    }

    YawControl_SetInput(Vyaw, yaw_rx_tick);
    /* 右摇杆恢复为角速度控制，方向保持当前已经调对的映射。 */
    yaw_timed_out = ((sys_ticks - yaw_rx_tick) > YAW_TIMEOUT_MS) ? 1U : 0U;
    if (yaw_timed_out || (fabsf((float)Vyaw - YAW_CENTER_VALUE) <= YAW_DEADBAND)) {
        V_rud = 0;
    } else {
        yaw_norm = (YAW_CENTER_VALUE - (float)Vyaw) / YAW_CENTER_VALUE;
        yaw_norm = clampf(yaw_norm, -1.0f, 1.0f);
        V_rud = (int16_t)(yaw_norm * MANUAL_RUD_MAX);
    }

    Vspeeds.thr = V_thr;
    Vspeeds.ail = V_ail;
    Vspeeds.rud = V_rud;
}

void Task_2ms(void)
{
}

void Task_10ms(void)
{
}

void Task_50ms(void)
{
}

void Task_100ms(void)
{
    OLED_ShowString(0, 0, "Pitch: ", 16, 0);
    OLED_Showdecimal(40, 0, MM.pitch, 3, 1, 16, 0);

    OLED_ShowString(0, 2, "Roll:", 16, 0);
    OLED_Showdecimal(40, 2, MM.roll, 3, 1, 16, 0);

    OLED_ShowString(0, 4, "Yaw:  ", 16, 0);
    OLED_Showdecimal(40, 4, MM.yaw, 3, 1, 16, 0);
}

void Task_500ms(void)
{
}

void Task_1s(void)
{
    printf("Roll: %.2f\n", MM.pitch);
    printf("Pitch: %.2f\n", MM.roll);
    printf("Yaw:  %.2f\n", MM.yaw);
}

void Task_Register_Init(void)
{
    Task_Register(Task_1ms, TASK_SLICE_1MS);
    Task_Register(Task_2ms, TASK_SLICE_2MS);
    Task_Register(Task_10ms, TASK_SLICE_10MS);
    Task_Register(Task_50ms, TASK_SLICE_50MS);
    Task_Register(Task_100ms, TASK_SLICE_100MS);
    Task_Register(Task_500ms, TASK_SLICE_500MS);
    Task_Register(Task_1s, TASK_SLICE_1S);
}

uint8_t Task_Register(void (*task_func)(void), time_slice_t slice)
{
    if (task_count >= MAX_TASKS || task_func == NULL) {
        return 0;
    }

    task_list[task_count].task_func = task_func;
    task_list[task_count].slice = slice;
    task_list[task_count].last_run = sys_ticks - (slice / 2);
    task_list[task_count].enabled = 1;

    task_count++;
    return 1;
}

void Task_SetEnable(void (*task_func)(void), uint8_t enable)
{
    int i;

    for (i = 0; i < task_count; i++) {
        if (task_list[i].task_func == task_func) {
            task_list[i].enabled = enable;
            break;
        }
    }
}

void Task_Scheduler(void)
{
    uint32_t current_ticks = sys_ticks;
    int i;

    for (i = 0; i < task_count; i++) {
        if (task_list[i].enabled &&
            (current_ticks - task_list[i].last_run) >= task_list[i].slice) {
            task_list[i].task_func();
            task_list[i].last_run = current_ticks;
        }
    }
}
