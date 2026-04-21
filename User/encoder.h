#ifndef __ENCODER_H
#define __ENCODER_H

#include "Hearfile.h"

// 编码器参数
#define ENCODER_PPR          13      // 编码器基础脉冲数
#define ENCODER_MULTIPLE     4      // 4倍频
#define Jsb 30
#define ENCODER_TOTAL_PULSE  (ENCODER_PPR * ENCODER_MULTIPLE * Jsb)  // 28脉冲/转

// 速度计算参数
#define SPEED_SAMPLE_TIME    10     // 速度采样时间(ms)
//#define RPM_CALC_FACTOR      (60000 / (ENCODER_TOTAL_PULSE * SPEED_SAMPLE_TIME)) // 计算RPM的系数
#define RPM_CALC_FACTOR      (ENCODER_TOTAL_PULSE * SPEED_SAMPLE_TIME)// 计算RPM的系数
static const struct {
  GPIO_TypeDef *A_Port; uint16_t A_Pin;
  GPIO_TypeDef *B_Port; uint16_t B_Pin;
}encoder_pins[4] = {
  {GPIOA, GPIO_PIN_5,  GPIOA, GPIO_PIN_4},   // AA AB
  {GPIOA, GPIO_PIN_6,  GPIOA, GPIO_PIN_7},   // BA BB
  {GPIOA, GPIO_PIN_11,  GPIOA, GPIO_PIN_12}, // CA CB
  {GPIOC, GPIO_PIN_15,  GPIOC, GPIO_PIN_14}  // DA DB
};

typedef struct {
  volatile int32_t count; // 编码器计数值
  int32_t last_count;     // 上次计数值
  int16_t speed_rpm;      // 转速 RPM
  GPIO_TypeDef *A_Port;   // A相端口
  uint16_t A_Pin;         // A相引脚
  GPIO_TypeDef *B_Port;   // B相端口  
  uint16_t B_Pin;         // B相引脚
  uint8_t last_A_state;   // 上次A相状态
  uint8_t last_B_state;   // 上次B相状态
}Encoder_TypeDef;


void Encoder_Init(void);
void Encoder_Update(Encoder_TypeDef *encoder, uint8_t motor_id);
void Encoder_UpdateSpeed(void);
int16_t Encoder_GetSpeed(uint8_t motor_id);
int32_t Encoder_GetPosition(uint8_t motor_id);
void Encoder_ResetPosition(uint8_t motor_id);
void Encoder_ResetAllPosition(void);



#endif

/**************************************** Luochaoshun ***************************************/
