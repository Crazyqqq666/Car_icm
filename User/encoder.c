#include "encoder.h"

// 全局编码器结构体数组，存储4个电机（A、B、C、D）的编码器数据
Encoder_TypeDef encoders[4];

// uint32_t current_test;  // 调试用变量（已注释）
// uint32_t delta_test;    // 调试用变量（已注释）

// 编码器初始化函数
// 功能：初始化4个电机的编码器GPIO引脚配置、计数器清零、读取初始状态
void Encoder_Init(void)
{
    // 遍历4个电机的编码器（索引0-3对应电机A、B、C、D）
    for (int i = 0; i < 4; i++) {
        // 配置每个编码器的A相和B相GPIO引脚
        encoders[i].A_Port = encoder_pins[i].A_Port; // A相GPIO端口（如GPIOA）
        encoders[i].A_Pin  = encoder_pins[i].A_Pin;  // A相GPIO引脚（如GPIO_PIN_4）
        encoders[i].B_Port = encoder_pins[i].B_Port; // B相GPIO端口（如GPIOB）
        encoders[i].B_Pin  = encoder_pins[i].B_Pin;  // B相GPIO引脚（如GPIO_PIN_6）

        // 初始化编码器计数和速度相关变量
        encoders[i].count      = 0; // 当前脉冲计数（绝对位置）
        encoders[i].last_count = 0; // 上次采样的脉冲计数（用于计算速度）
        encoders[i].speed_rpm  = 0; // 当前转速（RPM，每分钟转数）

        // 读取编码器A相和B相的初始电平状态，用于后续边沿检测
        encoders[i].last_A_state = HAL_GPIO_ReadPin(encoders[i].A_Port, encoders[i].A_Pin); // A相初始状态
        encoders[i].last_B_state = HAL_GPIO_ReadPin(encoders[i].B_Port, encoders[i].B_Pin); // B相初始状态
    }
}

// 编码器更新函数（正交解码核心算法）
// 功能：检测编码器A、B相电平变化，根据正交编码原理判断旋转方向并更新脉冲计数
// 参数：
//   encoder: 指向当前编码器结构体的指针
//   motor_id: 电机ID（0-3），标识是哪个电机的编码器
void Encoder_Update(Encoder_TypeDef *encoder, uint8_t motor_id)
{
    // 静态变量：记录每个电机上次更新的时间戳，用于软件防抖
    static uint32_t last_time[4] = {0};
    uint32_t current_time        = HAL_GetTick(); // 获取当前系统时间（毫秒）

    // 软件防抖处理（当前被注释，可根据需要启用）
    // 防止机械振动或电气噪声导致的误触发
    // if (current_time - last_time[motor_id] < 2) { // 2ms防抖时间
    //   return;  // 时间间隔太短，跳过本次更新，避免误计数
    // }
    last_time[motor_id] = current_time; // 更新当前电机的时间戳

    // 读取当前A相和B相的电平状态
    uint8_t current_A = HAL_GPIO_ReadPin(encoder->A_Port, encoder->A_Pin); // 当前A相状态
    uint8_t current_B = HAL_GPIO_ReadPin(encoder->B_Port, encoder->B_Pin); // 当前B相状态

    // 检测A相或B相是否有电平变化（只有变化时才进行解码计算）
    if (encoder->last_A_state != current_A || encoder->last_B_state != current_B) {
        // 正交编码器四倍频解码算法（检测A、B两相的所有边沿变化）

        // 情况1：A相发生上升沿（电平从0变为1）
        if (encoder->last_A_state == 0 && current_A == 1) {
            if (current_B == 0) {
                encoder->count++; // A相上升沿时B相为低电平 → 顺时针旋转（正转）
            } else {
                encoder->count--; // A相上升沿时B相为高电平 → 逆时针旋转（反转）
            }
        }
        // 情况2：B相发生上升沿（电平从0变为1）
        else if (encoder->last_B_state == 0 && current_B == 1) { // B相上升沿
            if (current_A == 0) {
                encoder->count--; // B相上升沿时A相为低电平 → 逆时针旋转（反转）
            } else {
                encoder->count++; // B相上升沿时A相为高电平 → 顺时针旋转（正转）
            }
        }
        // 情况3：A相发生下降沿（电平从1变为0）
        else if (encoder->last_A_state == 1 && current_A == 0) { // A相下降沿
            if (current_B == 1) {
                encoder->count++; // A相下降沿时B相为高电平 → 顺时针旋转（正转）
            } else {
                encoder->count--; // A相下降沿时B相为低电平 → 逆时针旋转（反转）
            }
        }
        // 情况4：B相发生下降沿（电平从1变为0）
        else if (encoder->last_B_state == 1 && current_B == 0) { // B相下降沿
            if (current_A == 1) {
                encoder->count--; // B相下降沿时A相为高电平 → 逆时针旋转（反转）
            } else {
                encoder->count++; // B相下降沿时A相为低电平 → 顺时针旋转（正转）
            }
        }
    }
    // 更新A相和B相的最后状态，为下次边沿检测做准备
    encoder->last_A_state = current_A; // 保存当前A相状态为下次比较用
    encoder->last_B_state = current_B; // 保存当前B相状态为下次比较用
}

// 速度更新函数（定时调用）
// 功能：根据编码器脉冲变化计算各电机的实时转速（RPM）
void Encoder_UpdateSpeed(void)
{
    // 静态变量：记录上次速度计算的时间，用于计算时间间隔
    static uint32_t last_time = 0;
    uint32_t current_time     = HAL_GetTick();            // 当前系统时间（毫秒）
    uint32_t delta_time       = current_time - last_time; // 自上次计算以来的时间差（毫秒）

    // current_test = current_time;  // 调试用（已注释）
    // delta_test = delta_time;      // 调试用（已注释）

    // 检查是否达到速度采样周期（SPEED_SAMPLE_TIME定义在头文件中，通常是10ms）
    if (delta_time >= SPEED_SAMPLE_TIME) {
        // 遍历4个电机，计算各自的速度
        for (int i = 0; i < 4; i++) {
            // 计算采样周期内的脉冲变化量（本次计数 - 上次计数）
            int32_t delta_count = encoders[i].count - encoders[i].last_count;

            // 计算转速公式：RPM = (脉冲变化量 × 60000) / (每转总脉冲数 × 采样时间)
            // 详细说明：
            //   delta_count: 采样时间内编码器脉冲的变化数量
            //   60000: 将时间单位从毫秒转换为分钟（60秒 × 1000毫秒）
            //   ENCODER_TOTAL_PULSE: 电机转一圈产生的总脉冲数（取决于编码器分辨率和减速比）
            //   SPEED_SAMPLE_TIME: 采样时间间隔（毫秒）
            // 使用整数运算提高执行效率，避免浮点运算的CPU开销
            encoders[i].speed_rpm = (delta_count * 60000) / (ENCODER_TOTAL_PULSE * SPEED_SAMPLE_TIME);

            // 更新上次计数值，为下一次速度计算做准备
            encoders[i].last_count = encoders[i].count;
        }
        // 更新上次计算时间，为下次采样周期判断做准备
        last_time = current_time;
    }
}

// 获取指定电机的当前转速
// 参数：motor_id - 电机ID（0=A电机, 1=B电机, 2=C电机, 3=D电机）
// 返回：当前转速（RPM），正值表示正转，负值表示反转，超出范围返回0
int16_t Encoder_GetSpeed(uint8_t motor_id)
{
    // 边界检查：防止数组越界访问
    if (motor_id >= 4) return 0;
    // 返回指定电机的当前转速
    return encoders[motor_id].speed_rpm;
}

// 获取指定电机的当前位置（脉冲数）
// 参数：motor_id - 电机ID（0=A电机, 1=B电机, 2=C电机, 3=D电机）
// 返回：当前脉冲计数（绝对位置），超出范围返回0
int32_t Encoder_GetPosition(uint8_t motor_id)
{
    // 边界检查：防止数组越界访问
    if (motor_id >= 4) return 0;
    // 返回指定电机的当前脉冲计数（绝对位置）
    return encoders[motor_id].count;
}

// 重置指定电机的位置计数器
// 功能：将指定电机的脉冲计数清零，同时清零速度计算相关的上次计数值
// 参数：motor_id - 电机ID（0=A电机, 1=B电机, 2=C电机, 3=D电机）
void Encoder_ResetPosition(uint8_t motor_id)
{
    // 边界检查：防止数组越界访问
    if (motor_id >= 4) return;
    encoders[motor_id].count      = 0; // 当前脉冲计数清零
    encoders[motor_id].last_count = 0; // 上次脉冲计数清零（为速度计算做准备）
}

// 重置所有电机的位置计数器
// 功能：将4个电机的脉冲计数全部清零
void Encoder_ResetAllPosition(void)
{
    // 遍历4个电机，依次调用单个电机的重置函数
    for (int i = 0; i < 4; i++) {
        Encoder_ResetPosition(i); // 重置第i个电机的位置
    }
}
