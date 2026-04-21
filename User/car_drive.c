#include "car_drive.h"

extern ICM20602 MM;

Motor_Config motorConfig[4] = { /* A B C D */
  {
	  .channel = TIM_CHANNEL_1,
    .IN2_Port = GPIOA, 
    .IN2_Pin = GPIO_PIN_15,
    .IN1_Port = GPIOB,
    .IN1_Pin = GPIO_PIN_3
  },
  {
    .channel = TIM_CHANNEL_2,
    .IN2_Port = GPIOB,
    .IN2_Pin = GPIO_PIN_5,
    .IN1_Port = GPIOB,
    .IN1_Pin = GPIO_PIN_4
  },
  {
    .channel = TIM_CHANNEL_3,
    .IN2_Port = GPIOA,
    .IN2_Pin = GPIO_PIN_8,
    .IN1_Port = GPIOB,
    .IN1_Pin = GPIO_PIN_15
  },
  {
    .channel = TIM_CHANNEL_4,
    .IN2_Port = GPIOB,
    .IN2_Pin = GPIO_PIN_13,
    .IN1_Port = GPIOB,
    .IN1_Pin = GPIO_PIN_14

  }
};


/* 电机初始化 */
void Motor_Init(void)
{
  // 启动所有电机PWM通道
	HAL_TIM_PWM_Start(&htim2,TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim2,TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim2,TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim2,TIM_CHANNEL_4);
    
//  HAL_GPIO_WritePin(MOTOR_STBY_GPIO_Port, MOTOR_STBY_GPIO_Pin, GPIO_PIN_SET);  // 使能驱动
	Mecanum_Stop();  //初始状态电机停止
}


/* 电机控制核心 */
void Motor_Control(uint8_t motor, Motor_Direction direction, uint16_t speed)
{
	if(motor>=4) return;
  Motor_Config *config = &motorConfig[motor];
    
  // 限制速度范围
  if (speed > PWM_MAX) speed = PWM_MAX;
    
  switch (direction) {
    case MOTOR_FORWARD:
      HAL_GPIO_WritePin(config->IN1_Port, config->IN1_Pin, GPIO_PIN_SET);
      HAL_GPIO_WritePin(config->IN2_Port, config->IN2_Pin, GPIO_PIN_RESET);
      break;
   case MOTOR_BACKWARD:
      HAL_GPIO_WritePin(config->IN1_Port, config->IN1_Pin, GPIO_PIN_RESET);
      HAL_GPIO_WritePin(config->IN2_Port, config->IN2_Pin, GPIO_PIN_SET);
      break;
   case MOTOR_STOP:
      HAL_GPIO_WritePin(config->IN1_Port, config->IN1_Pin, GPIO_PIN_RESET);
      HAL_GPIO_WritePin(config->IN2_Port, config->IN2_Pin, GPIO_PIN_RESET);
      speed = 0;
      break;
  }   
  // 设置PWM值
  __HAL_TIM_SET_COMPARE(&htim2,config->channel,speed);
}

/* 电机输出核心 */
void Motor_SetPWM(uint8_t motor, int16_t pwm)
{
	if(motor>=4) return;
  // 限制PWM范围
  if (pwm > PWM_MAX) pwm = PWM_MAX;
  if (pwm < -PWM_MAX) pwm = -PWM_MAX;
    
  // 根据PWM正负值设置方向和速度
  if (pwm > 0) {
    Motor_Control(motor, MOTOR_FORWARD, pwm);
  } else if (pwm < 0) {
    Motor_Control(motor, MOTOR_BACKWARD, -pwm);
  } else {
    Motor_Control(motor, MOTOR_STOP, 0);
  }
}

void Mecanum_Stop(void)
{
    Motor_Control(MOTOR_A, MOTOR_STOP, 0);
		Motor_Control(MOTOR_B, MOTOR_STOP, 0);
		Motor_Control(MOTOR_C, MOTOR_STOP, 0);
		Motor_Control(MOTOR_D, MOTOR_STOP, 0);
}

/**************************************** Luochaoshun ***************************************/
