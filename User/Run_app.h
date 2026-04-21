#ifndef __RUN_APP_H
#define __RUN_APP_H

#include "Hearfile.h"

typedef enum {
    TASK_SLICE_1MS   = 1,
    TASK_SLICE_2MS   = 2,
    TASK_SLICE_5MS   = 5,
    TASK_SLICE_10MS  = 10,
    TASK_SLICE_50MS  = 50,
    TASK_SLICE_100MS = 100,
    TASK_SLICE_500MS = 500,
    TASK_SLICE_1S    = 1000
} time_slice_t;

typedef struct {
    void (*task_func)(void); // 任务函数指针
    time_slice_t slice;      // 时间片大小
    uint32_t last_run;       // 上次运行时间
    uint8_t enabled;         // 任务使能标志
} task_control_block_t;


uint8_t Task_Register(void (*task_func)(void), time_slice_t slice);
void Task_SetEnable(void (*task_func)(void), uint8_t enable);
void Task_Scheduler(void);

void Task_Register_Init(void);

#endif

/**************************************** Luochaoshun ***************************************/
