
/*

# 麦克纳姆轮小车控制工程文档

## 一、工程概述
本项目是一个基于STM32F103单片机的麦克纳姆轮小车控制系统，采用HAL库开发。系统实现了通过串口遥控小车运动、IMU传感器数据采集显示、PID电机控制等功能。

**硬件配置：**
- 主控芯片：STM32F103C8T6
- 传感器：ICM20602六轴陀螺仪（I2C2接口）
- 显示模块：OLED显示屏（I2C1接口）
- 电机驱动：4个直流减速电机（TIM2 PWM输出）
- 编码器：4个AB相编码器（外部中断读取）
- 通信：串口1（115200波特率）

---

## 二、目录结构

Car_icm20602/
├── Core/                       # STM32CubeMX生成的核心代码
│   ├── Inc/                    # 头文件（gpio.h, i2c.h, tim.h, usart.h等）
│   └── Src/                   # 源文件
├── MDK-ARM/User/              # 用户代码（主要业务逻辑）
│   ├── main.c                 # 主函数入口
│   ├── Hearfile.h             # 统一头文件包含
│   ├── Run_app.h/c            # 任务调度系统
│   ├── ICM20602.h/c           # 陀螺仪驱动
│   ├── pid.h/c                # PID控制算法
│   ├── car_drive.h/c          # 电机驱动
│   ├── encoder.h/c            # 编码器读取
│   ├── car_control.h/c        # 小车运动学分析
│   ├── oled.h/c               # OLED显示驱动
│   ├── filter.h/c              # 滤波器算法
│   ├── it.h/c                 # 中断处理
│   └── beep.h/c               # 蜂鸣器驱动
└── Drivers/                   # HAL库驱动

---

## 三、核心模块详解

### 1. 主函数模块 (main.c)

**main函数流程：**
HAL_Init() → SystemClock_Config() → Task_Register_Init()
→ MX_GPIO_Init() → MX_TIMx_Init() → MX_USARTx_Init()
→ MX_I2Cx_Init() → 硬件初始化 → 任务调度循环


**系统时钟配置：**
- HSE外部晶振：8MHz
- PLL倍频：9倍频 → 72MHz主频
- APB1总线时钟：36MHz（TIM2-4使用）
- APB2总线时钟：72MHz

---

### 2. 任务调度系统 (Run_app.h / Run_app.c)

这是一个时间片轮询调度器，类似于RTOS的简化版本。

#### 核心数据类型

```c
// 时间片枚举 - 定义任务执行的时间间隔
typedef enum {
    TASK_SLICE_1MS   = 1,    // 1毫秒执行一次
    TASK_SLICE_2MS   = 2,    // 2毫秒执行一次
    TASK_SLICE_5MS   = 5,    // 5毫秒执行一次
    TASK_SLICE_10MS  = 10,   // 10毫秒执行一次
    TASK_SLICE_50MS  = 50,   // 50毫秒执行一次
    TASK_SLICE_100MS = 100,  // 100毫秒执行一次
    TASK_SLICE_500MS = 500,  // 500毫秒执行一次
    TASK_SLICE_1S    = 1000  // 1秒执行一次
} time_slice_t;

// 任务控制块 - 管理每个任务的状态
typedef struct {
    void (*task_func)(void);  // 任务函数指针
    time_slice_t slice;        // 时间片大小（任务执行间隔）
    uint32_t last_run;        // 上次运行时间（系统滴答计数）
    uint8_t enabled;          // 任务使能标志（1=启用，0=禁用）
} task_control_block_t;
```

#### 函数说明

| 函数名 | 参数 | 返回值 | 功能 |
|--------|------|--------|------|
| `Task_Register` | task_func: 任务函数指针, slice: 时间片 | uint8_t (0失败/1成功) | 注册新任务到调度器 |
| `Task_SetEnable` | task_func: 任务函数, enable: 使能标志 | void | 启用/禁用指定任务 |
| `Task_Scheduler` | 无 | void | 任务调度器（主循环中调用） |
| `Task_Register_Init` | 无 | void | 初始化并注册所有任务 |

#### 已注册的任务

| 任务名 | 时间片 | 功能 |
|--------|--------|------|
| Task_1ms | 1ms | 串口数据接收解析 |
| Task_2ms | 2ms | 预留（高频任务） |
| Task_10ms | 10ms | 预留（控制算法） |
| Task_50ms | 50ms | 预留 |
| Task_100ms | 100ms | OLED显示刷新 |
| Task_500ms | 500ms | 预留 |
| Task_1s | 1s | 串口打印传感器数据 |

---

### 3. ICM20602陀螺仪模块 (ICM20602.h / ICM20602.c)

ICM20602是一款六轴传感器（3轴加速度计+3轴陀螺仪），通过I2C通信。

#### 传感器数据结构体

```c
typedef struct ICM20602 {
    // === 原始数据（未经处理）===
    int16_t AccX;      // X轴加速度原始值（16位有符号）
    int16_t AccY;      // Y轴加速度原始值
    int16_t AccZ;      // Z轴加速度原始值
    int16_t GyroX;     // X轴角速度原始值（°/s）
    int16_t GyroY;     // Y轴角速度原始值
    int16_t GyroZ;     // Z轴角速度原始值
    int16_t rawTemp;   // 温度原始值

    // === 融合后的角度（欧拉角）===
    float yaw;         // 偏航角/航向角（绕垂直轴旋转，-180~180°）
    float roll;        // 翻滚角/横滚角（绕前进轴旋转，-90~90°）
    float pitch;       // 俯仰角（绕侧向轴旋转，-90~90°）
    float temp;        // 实际温度值（℃）

    // === 四元数（用于姿态解算）===
    float q0, q1, q2, q3;  // 四元数表示
} ICM20602;
```

#### 关键配置宏

| 宏名 | 默认值 | 含义 |
|------|--------|------|
| `ICM20602_ADDRESS` | 0x69 | I2C设备地址（ADD接VCC，接GND为0x68） |
| `ICM20602_USE_Filter` | 1 | 是否使用滤波器 |
| `ICM20602_CALIBRATION_LEVEL` | 2 | 软件校准等级（0最严格，2最宽松） |

#### 函数说明

| 函数名 | 参数 | 返回值 | 功能 |
|--------|------|--------|------|
| `ICM20602_Init` | hi2c: I2C句柄, _this: 传感器结构体 | void | 初始化ICM20602传感器 |
| `ICM20602_Get_Angle` | this: 传感器结构体 | void | 互补滤波算法（适合低漂移） |
| `ICM20602_Get_Angle_Plus` | this: 传感器结构体 | void | Madgwick四元数算法（无万向锁） |
| `ICM20602_SoftCalibrate` | calibration_samples: 采样数 | int8_t | 软件校准（强力抑制Z轴漂移） |
| `ICM20602_GetTemp` | this: 传感器结构体 | float | 读取温度值 |
| `ICM20602_Sleep` | 无 | void | 进入睡眠模式 |
| `ICM20602_Wake` | 无 | void | 唤醒传感器 |
| `ICM20602_ID` | 无 | uint8_t | 读取传感器ID（检测连接） |

#### 初始化流程说明

ICM20602_Init函数内部配置：
1. 设置陀螺仪量程：±2000°/s
2. 设置加速度计量程：±16g
3. 配置数字低通滤波器(DLPF)：41Hz带宽
4. 设置采样率：50Hz（20ms采样周期）
5. 配置时钟源：PLL（使用Z轴陀螺仪）

---

### 4. PID控制算法 (pid.h / pid.c)

PID控制器用于精确控制电机转速。

#### PID结构体

```c
typedef struct {
    float kp;             // 比例系数（Proportional）
    float ki;             // 积分系数（Integral）
    float kd;             // 微分系数（Derivative）
    float out_max;       // 输出最大值限制
    float out_min;       // 输出最小值限制
    float last_output;   // 上一次PID输出值
    float error;         // 当前误差（期望值-实际值）
    float last_error;    // 上一次误差
    float integrate;     // 误差积分（累积误差）
    float integrate_max; // 积分上限（防止积分饱和）
    float Derror;        // 误差微分
    float last_Derror;   // 上一次误差微分
    float DDerror;       // 误差微分的微分（二阶微分）
} _PID;

// 电机速度环PID（4个电机）
typedef struct {
    _PID A, B, C, D;      // 4个电机的PID参数
} _PID_Motor;

// 电机位置环PID
typedef struct {
    _PID A, B, C, D;
} _PID_Pos_Motor;
```

#### 函数说明

| 函数名 | 参数 | 返回值 | 功能 |
|--------|------|--------|------|
| `PID_Init` | pid: PID结构体指针, p/i/d: PID系数, Integrate_max: 积分上限, outmax/outmin: 输出限幅 | void | 初始化PID参数 |
| `PID_Compute_Position` | pid: PID指针, set_value: 期望值, now_value: 实际值, Dt: 采样时间 | float | 位置式PID计算 |
| `PID_Compute_Increm` | pid: PID指针, set_value: 期望值, now_value: 实际值 | float | 增量式PID计算 |
| `PID_Reset` | pid: PID指针 | void | 重置PID状态 |
| `PID_SetOutClamp` | pid: PID指针, max/min: 限幅值 | void | 设置输出限幅 |
| `yaw_pid_updata` | pid: PID指针, control_yaw: 目标航向, now_yaw: 当前航向, Dtime: 时间间隔 | float | 航向角PID控制 |

#### PID参数说明

| 参数 | 作用 | 调节建议 |
|------|------|----------|
| **kp (比例)** | 快速响应误差，kp越大响应越快，但过大会振荡 | 先调大观察振荡，再减小 |
| **ki (积分)** | 消除稳态误差，ki越大消除越快，但过大会超调 | 系统稳定后加入 |
| **kd (微分)** | 抑制超调，kd越大越平稳 | 有振荡时加入 |

#### 本项目的PID初始化参数

```c
// 速度环PID（用于MotorControl_Update）
PID_Init(&Car_PID.A, 0.52, 0.2, 0, 500, 999, -999);
// 参数：Kp=0.52, Ki=0.2, Kd=0, 积分上限=500, 输出限幅±999

// 位置环PID（用于Pos_Motor_init）
PID_Init(&Pos_PID.A, 0.8, 0.1, 0.05, 250, 500, -500);
// 参数：Kp=0.8, Ki=0.1, Kd=0.05, 积分上限=250, 输出限幅±500
```

---

### 5. 电机驱动模块 (car_drive.h / car_drive.c)

控制4个麦克纳姆轮电机的PWM输出和方向。

#### 关键定义

```c
#define PWM_MAX 999        // PWM最大值（定时器溢出值）

// 电机编号
enum {
    MOTOR_A = 0,  // 左前轮
    MOTOR_B = 1,  // 右前轮
    MOTOR_C = 2,  // 左后轮
    MOTOR_D = 3   // 右后轮
};

// 电机方向
typedef enum {
    MOTOR_FORWARD = 0,   // 正转（前进）
    MOTOR_BACKWARD = 1, // 反转（后退）
    MOTOR_STOP = 2       // 停止
} Motor_Direction;

// 电机配置结构体
typedef struct {
    uint32_t channel;        // TIM通道（TIM_CHANNEL_1~4）
    GPIO_TypeDef *IN1_Port;  // IN1引脚端口
    uint16_t IN1_Pin;        // IN1引脚编号
    GPIO_TypeDef *IN2_Port;  // IN2引脚端口
    uint16_t IN2_Pin;        // IN2引脚编号
} Motor_Config;
```

#### 函数说明

| 函数名 | 参数 | 返回值 | 功能 |
|--------|------|--------|------|
| `Motor_Init` | 无 | void | 初始化4个电机PWM输出 |
| `Motor_Control` | motor: 电机编号(0-3), direction: 方向, speed: 速度(0-999) | void | 控制单个电机 |
| `Motor_SetPWM` | motor: 电机编号, pwm: PWM值(-999~+999) | void | 直接设置PWM（自动处理方向） |
| `Mecanum_Stop` | 无 | void | 停止所有电机 |

#### 电机控制原理

电机驱动采用TB6612双H桥芯片：
- IN1=1, IN2=0 → 正转
- IN1=0, IN2=1 → 反转
- IN1=0, IN2=0 → 停止（刹车）
- PWM控制速度（占空比）

---

### 6. 编码器模块 (encoder.h / encoder.c)

读取4个电机的转速和位置（AB相正交编码器）。

#### 关键定义

```c
#define ENCODER_PPR       13    // 编码器基础脉冲数（每转）
#define ENCODER_MULTIPLE  4     // 4倍频（软件四分频）
#define Jsb               30    // 减速比（电机减速箱减速比）
// 总脉冲数 = 13 × 4 × 30 = 1560 脉冲/轮转

#define SPEED_SAMPLE_TIME 10    // 速度采样时间（ms）

// 编码器结构体
typedef struct {
    volatile int32_t count;     // 累计脉冲计数（带符号，支持反转）
    int32_t last_count;         // 上次计数值（用于计算差值）
    int16_t speed_rpm;          // 当前转速（转/分钟）
    GPIO_TypeDef *A_Port;       // A相 GPIO端口
    uint16_t A_Pin;             // A相 GPIO引脚
    GPIO_TypeDef *B_Port;       // B相 GPIO端口
    uint16_t B_Pin;             // B相 GPIO引脚
    uint8_t last_A_state;       // A相上次状态（用于边沿检测）
    uint8_t last_B_state;        // B相上次状态
} Encoder_TypeDef;
```

#### 函数说明

| 函数名 | 参数 | 返回值 | 功能 |
|--------|------|--------|------|
| `Encoder_Init` | 无 | void | 初始化4个编码器 |
| `Encoder_Update` | encoder: 编码器结构体, motor_id: 电机编号 | void | 更新编码器计数（外部中断调用） |
| `Encoder_UpdateSpeed` | 无 | void | 计算所有电机转速 |
| `Encoder_GetSpeed` | motor_id: 电机编号(0-3) | int16_t | 获取指定电机转速(RPM) |
| `Encoder_GetPosition` | motor_id: 电机编号 | int32_t | 获取指定电机位置(脉冲数) |
| `Encoder_ResetPosition` | motor_id: 电机编号 | void | 清零指定电机位置 |
| `Encoder_ResetAllPosition` | 无 | void | 清零所有电机位置 |

#### 编码器引脚分配

| 电机 | A相 | B相 |
|------|-----|-----|
| MOTOR_A | PA5 | PA4 |
| MOTOR_B | PA6 | PA7 |
| MOTOR_C | PA11 | PA12 |
| MOTOR_D | PC15 | PC14 |

---

### 7. 小车运动控制 (car_control.h / car_control.c)

实现麦克纳姆轮运动学分析，将期望速度分解到4个轮子。

#### 关键定义

```c
// 45度余弦值（用于运动分解）
#define COS_45_DEGREES (sqrt(2) / 2.f)  // ≈0.7071

// 电机最大转速(RPM)
#define MAX_SPEED_RPM 500

// 三维速度向量联合体
typedef union {
    struct {
        float thr;  // 油门/前进方向速度（正向=前进）
        float ail;  // 横向速度（正向=右移）
        float rud;  // 旋转速度（正向=逆时针旋转）
    };
    float axis[3];   // 数组形式访问
} Axis3f;
```

#### 麦克纳姆轮运动原理

   A(左前)          B(右前)
     ○─────────────○
     │           ↑
     │    thr→   │
     │           │
     │    ←ail   │
     │           │
     │   rud?    │
     ○─────────────○
   C(左后)          D(右后)

**轮子速度计算公式：**

```c
// V.thr: 前进速度, V.ail: 横移速度, V.rud: 旋转速度
motor[MOTOR_A] = (COS_45 * thr) - (COS_45 * ail) - rud;
motor[MOTOR_B] = (COS_45 * thr) + (COS_45 * ail) + rud;
motor[MOTOR_C] = (COS_45 * thr) - (COS_45 * ail) + rud;
motor[MOTOR_D] = (COS_45 * thr) + (COS_45 * ail) - rud;
```

#### 函数说明

| 函数名 | 参数 | 返回值 | 功能 |
|--------|------|--------|------|
| `Car_Motor_init` | 无 | void | 初始化速度环PID |
| `Pos_Motor_init` | 无 | void | 初始化位置环PID |
| `World_Kinematic_Analysis` | V: 三维速度向量 | float* | 运动学分析，返回4轮速度 |
| `MotorControl_Update` | speede: 目标速度 | void | 更新电机PID控制 |
| `Set_Position_Target` | motor_id: 电机号, target: 目标位置 | void | 设置位置环目标 |
| `Get_Position_Target` | motor_id: 电机号 | int32_t | 获取位置环目标 |

---

### 8. 滤波器模块 (filter.h / filter.c)

提供两种滤波器：PT2二阶低通滤波器和卡尔曼滤波器。

#### PT2滤波器结构体

```c
typedef struct {
    float cutoffHz;       // 截止频率（Hz）- 决定滤波强度
    float sampleRateHz;    // 采样频率（Hz）
    float a1, a2;         // 滤波器系数a
    float b0, b1, b2;     // 滤波器系数b
    float x1, x2;         // 上一次、上上次输入
    float y1, y2;         // 上一次、上上次输出
    uint8_t initialized;  // 初始化标志
} pt2Filter_t;
```

#### 卡尔曼滤波器结构体

```c
typedef struct {
    float q;   // 过程噪声协方差（模型不确定性）
    float r;   // 测量噪声协方差（传感器噪声）
    float x;   // 状态估计值（滤波后的值）
    float p;   // 估计误差协方差
    float k;   // 卡尔曼增益
} KalmanFilter;
```

#### 函数说明

| 函数名 | 参数 | 返回值 | 功能 |
|--------|------|--------|------|
| `pt2FilterInit` | filter: 滤波器指针, cutoffHz: 截止频率, sampleRateHz: 采样率 | void | 初始化PT2滤波器 |
| `pt2FilterApply` | filter: 滤波器指针, input: 输入值 | float | 应用PT2滤波 |
| `KalmanFilter_Init` | kf: 滤波器指针, q/r/x/p: 初始参数 | void | 初始化卡尔曼滤波器 |
| `KalmanFilter_Update` | kf: 滤波器指针, measurement: 测量值 | float | 卡尔曼滤波更新 |

#### 滤波器参数说明

**PT2滤波器：**
- `cutoffHz`：截止频率，越小滤波越强，但响应越慢（推荐10-50Hz）
- `sampleRateHz`：应与实际采样率一致

**卡尔曼滤波器：**
- `q`：过程噪声，模型不确定性大时调大（推荐0.001-0.1）
- `r`：测量噪声，传感器噪声大时调大（推荐0.1-1）
- `x`：初始估计值
- `p`：初始估计误差

---

### 9. OLED显示模块 (oled.h / oled.c)

0.96寸OLED显示屏驱动（I2C接口，SSD1306驱动芯片）。

#### 关键函数

| 函数名 | 参数 | 返回值 | 功能 |
|--------|------|--------|------|
| `OLED_Init` | 无 | void | 初始化OLED屏幕 |
| `OLED_Clear` | 无 | void | 清屏（全黑） |
| `OLED_ShowString` | x: 横坐标(0-127), y: 纵坐标(0-7), chr: 字符串, size: 字号, Color_Turn: 反显 | void | 显示字符串 |
| `OLED_ShowNum` | x, y, num, len, size2, Color_Turn | void | 显示整数 |
| `OLED_Showdecimal` | x, y, num, z_len(整数位), f_len(小数位), size2, Color_Turn | void | 显示浮点数 |
| `OLED_ShowCHinese` | x, y, no, Color_Turn | void | 显示中文 |
| `OLED_Set_Pos` | x, y | void | 设置光标位置 |
| `OLED_WR_CMD` | cmd: 命令 | void | 写命令 |
| `OLED_WR_DATA` | data: 数据 | void | 写数据 |

#### OLED屏幕参数

- 分辨率：128×64像素
- I2C地址：0x78
- 行数：8行（每行8像素）
- 列数：128列
- 字号：16（常用）、12、8

---

### 10. 中断处理模块 (it.c)

处理定时器中断、外部中断和串口接收中断。

#### 定时器中断

| 定时器 | 中断频率 | 用途 |
|--------|----------|------|
| TIM4 | 1ms | 电机PID控制、系统滴答计数 |
| TIM3 | 10ms | IMU传感器数据采集 |

#### 串口通信协议
数据格式：ASCII字符串，以\r\n结尾
示例： "123123000A\r\n"

字节分配：
[0-2]: Vx - 前后摇杆(000-200, 100为中心)
[3-5]: Vy - 左右摇杆(000-200, 100为中心)
[6-7]: 保留
[8]:   KEY_A - 按键状态
[9-15]: 保留


#### 函数说明

| 函数名 | 参数 | 返回值 | 功能 |
|--------|------|--------|------|
| `HAL_TIM_PeriodElapsedCallback` | htim: 定时器句柄 | void | 定时器周期中断回调 |
| `HAL_GPIO_EXTI_Callback` | GPIO_Pin: 中断引脚 | void | 外部中断回调（编码器） |
| `HAL_UART_RxCpltCallback` | huart: 串口句柄 | void | 串口接收完成中断 |

---

### 11. 统一头文件 (Hearfile.h)

所有用户头文件的统一包含，避免循环依赖。

```c
#include "stm32f1xx_hal.h"
#include "tim.h" "usart.h" "gpio.h"
#include "stdio.h" "math.h"

// 核心模块
#include "Run_app.h"    // 任务调度
#include "pid.h"        // PID算法
#include "it.h"         // 中断处理
#include "filter.h"     // 滤波器

// 用户模块
#include "beep.h"       // 蜂鸣器
#include "car_drive.h"   // 电机驱动
#include "encoder.h"    // 编码器
#include "car_control.h"// 小车控制

#include "oled.h"       // OLED显示
#include "ICM20602.h"   // 陀螺仪
```

---

## 四、数据流向图
                ┌─────────────────┐
                │   串口接收       │
                │ (Task_1ms)      │
                └────────┬────────┘
                         │ Vx, Vy, KEY_A
                         ▼
                ┌─────────────────┐
                │   速度解析       │
                │ Run_app.c       │
                └────────┬────────┘
                         │ V.thr, V.ail, V.rud
                         ▼
          ┌──────────────┼──────────────┐
          ▼              ▼              ▼
 ┌────────────┐  ┌────────────┐  ┌────────────┐
 │ 运动学分析  │  │ 运动学分析  │  │ 运动学分析  │
 │ World_Kine-│  │ World_Kine-│  │ World_Kine-│
 │ matic_     │  │ matic_     │  │ matic_     │
 │ Analysis   │  │ Analysis   │  │ Analysis   │
 └─────┬──────┘  └─────┬──────┘  └─────┬──────┘
       │               │               │
       ▼               ▼               ▼
 ┌────────────┐  ┌────────────┐  ┌────────────┐
 │   电机A     │  │   电机B    │  │   电机C    │
 │ PID+编码器  │  │ PID+编码器  │  │ PID+编码器  │
 └─────┬──────┘  └─────┬──────┘  └─────┬──────┘
       │               │               │
       ▼               ▼               ▼
 ┌────────────┐  ┌────────────┐  ┌────────────┐
 │ Motor_Set  │  │ Motor_Set  │  │ Motor_Set  │
 │   PWM      │  │   PWM      │  │   PWM      │
 └────────────┘  └────────────┘  └────────────┘
---

## 五、全局变量说明

| 变量名 | 类型 | 定义位置 | 说明 |
|--------|------|----------|------|
| `sys_ticks` | uint32_t | 系统 | 系统滴答计数器 |
| `MM` | ICM20602 | it.c | 陀螺仪数据结构体 |
| `Vspeeds` | Axis3f | it.c | 小车目标速度向量 |
| `Vx, Vy` | uint16_t | main.c | 串口接收的摇杆值 |
| `arxbuff` | uint8_t | main.c | 串口单字节接收缓冲 |
| `encoders[4]` | Encoder_TypeDef | encoder.c | 4个编码器数组 |
| `Car_PID` | _PID_Motor | car_control.c | 速度环PID |
| `Pos_PID` | _PID_Pos_Motor | car_control.c | 位置环PID |

---

## 六、关键参数汇总

| 参数 | 值 | 说明 |
|------|-----|------|
| 系统时钟 | 72MHz | HSE 8MHz × PLL 9 |
| PWM频率 | 72KHz/1000 = 72Hz | TIM2 72MHz/(999+1) |
| 串口波特率 | 115200 | UART1 |
| I2C1速率 | 100KHz | OLED使用 |
| I2C2速率 | 100KHz | ICM20602使用 |
| 电机PWM范围 | 0-999 | 占空比0-100% |
| 编码器分辨率 | 1560脉冲/转 | 13×4×30 |
| 陀螺仪量程 | ±2000°/s | |
| 加速度计量程 | ±16g | |

---

## 七、注意事项

1. **杜邦线质量**：ICM20602的杜邦线连接要牢固，否则角度会失控
2. **I2C地址**：`ICM20602_ADDRESS`默认为0x69（ADD接VCC），接GND为0x68
3. **编码器防抖**：encoder.c中预留了软件防抖，可根据实际情况开启
4. **PID参数**：不同重量的车需要调整PID参数
5. **串口协议**：上位机发送数据必须以0x0D 0x0A结尾

*/