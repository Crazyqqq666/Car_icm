#include "it.h"

Axis3f Vspeeds;
ICM20602 MM;

uint32_t timer_ticks = 0;
uint32_t rise_time = 0;
uint32_t time_us = 0;
volatile uint32_t pulse_start_time = 0;
volatile uint32_t pulse_width_ticks = 0;
volatile uint8_t pulse_captured = 0;
volatile uint32_t yaw_rx_tick = 0;

int distance_cm = 0;
int aa = 0;
int bb = 0;
int cc = 0;
int dd = 0;
int ee = 0;
int ff = 0;

extern Encoder_TypeDef encoders[4];

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    __HAL_GPIO_EXTI_CLEAR_IT(GPIO_Pin);
    switch (GPIO_Pin) {
        case GPIO_PIN_4:
            Encoder_Update(&encoders[0], 0);
            aa = encoders[0].count;
            break;
        case GPIO_PIN_6:
            Encoder_Update(&encoders[1], 1);
            bb = encoders[1].count;
            break;
        case GPIO_PIN_11:
            Encoder_Update(&encoders[2], 2);
            cc = encoders[2].count;
            break;
        case GPIO_PIN_14:
            Encoder_Update(&encoders[3], 3);
            dd = encoders[3].count;
            break;
        case GPIO_PIN_5:
            Encoder_Update(&encoders[0], 0);
            aa = encoders[0].count;
            break;
        case GPIO_PIN_7:
            Encoder_Update(&encoders[1], 1);
            bb = encoders[1].count;
            break;
        case GPIO_PIN_12:
            Encoder_Update(&encoders[2], 2);
            cc = encoders[2].count;
            break;
        case GPIO_PIN_15:
            Encoder_Update(&encoders[3], 3);
            dd = encoders[3].count;
            break;
        default:
            break;
    }
}

int a1 = 0;
int a2 = 0;
int a3 = 0;
int a4 = 0;

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM4) {
        /* TIM4 保持 1ms 电机速度环更新。 */
        MotorControl_Update(Vspeeds);
        timer_ticks++;

        a1 = Encoder_GetSpeed(0);
        a2 = Encoder_GetSpeed(1);
        a3 = Encoder_GetSpeed(2);
        a4 = Encoder_GetSpeed(3);

        if (timer_ticks == 0xFFFFFFFFU) {
            timer_ticks = 0;
        }
    } else if (htim->Instance == TIM3) {
        /* IMU 解算和 yaw 控制放在固定 10ms 定时里，避免任务调度抖动影响姿态闭环。 */
        ICM20602_Get_Angle_Plus(&MM);
        YawControl_Update(MM.yaw, 0.01f, HAL_GetTick());
    }
}

uint8_t USART_RX_BUF[USART_REC_LEN];
uint16_t USART_RX_NUM = 0;
uint8_t USART_RX_STA = 0;

uint8_t arxbuff;
uint8_t cmd;
uint8_t USART_data;
uint16_t Vx = 100;
uint16_t Vy = 100;
uint16_t Vyaw = 100;

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        uint8_t Res = arxbuff;
        static uint8_t zxH;
        static uint8_t zyH;
        static uint8_t rxH;
        static uint8_t ryH;
        static uint8_t y;

        cmd = Res & 0xF0;
        USART_data = Res & 0x0F;

        if (cmd == 0x10) {
            zxH = USART_data;
        } else if (cmd == 0x20) {
            Vx = (uint16_t)(zxH * 16U + USART_data);
        } else if (cmd == 0x30) {
            zyH = USART_data;
        } else if (cmd == 0x40) {
            Vy = (uint16_t)(zyH * 16U + USART_data);
            printf("Left X:%d\nLeft Y:%d\r\n", Vx, Vy);
        }

        if (cmd == 0x50) {
            rxH = USART_data;
        } else if (cmd == 0x60) {
            Vyaw = (uint16_t)(rxH * 16U + USART_data);
            /* 记录最近一次右摇杆数据时间，用于超时后自动按“松杆”处理。 */
            yaw_rx_tick = HAL_GetTick();
        } else if (cmd == 0x70) {
            ryH = USART_data;
        } else if (cmd == 0x80) {
            y = (uint8_t)(ryH * 16U + USART_data);
					printf("Left X:%d\nLeft Y:%d\r\n", Vyaw, y);
            (void)y;
        }

        HAL_UART_Receive_IT(&huart1, &arxbuff, 1);
    }
}
