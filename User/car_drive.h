#ifndef __CAR_DRIVE_H
#define __CAR_DRIVE_H

#include "Hearfile.h"

#define MOTOR_STBY_GPIO_Port GPIOA
#define MOTOR_STBY_GPIO_Pin  GPIO_PIN_5
#define PWM_MAX 999  

enum {
  MOTOR_A = 0,  //  0 ----- 1
  MOTOR_B,      //  |   ^   |
  MOTOR_C,      //  |       |
  MOTOR_D       //  3 ----- 2
};

typedef enum {
  MOTOR_FORWARD = 0,
  MOTOR_BACKWARD = 1,
  MOTOR_STOP = 2
}Motor_Direction;

typedef struct {
  uint32_t channel;
  GPIO_TypeDef *IN1_Port;
  uint16_t IN1_Pin;
  GPIO_TypeDef *IN2_Port;
  uint16_t IN2_Pin;
}Motor_Config;

void Motor_Init(void);
void Motor_Control(uint8_t motor, Motor_Direction direction, uint16_t speed);
void Motor_SetPWM(uint8_t motor, int16_t pwm);
void Mecanum_Stop(void);

#endif

/**************************************** Luochaoshun ***************************************/
