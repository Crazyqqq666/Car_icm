#ifndef __ICM20602_H
#define __ICM20602_H
#include "main.h"

/*
bilibili 小努班 UID:437280309
@time时间: 2025.8.24
@version版本:V1_2
@Encoding :UTF-8
@attention : 
1.注意杜邦线别用劣质的
2.ICM20602_CalibrateGyroZ&&ICM20602_CalibrateGyroAtTemperature的作用有待考究
3.如果打开INT要确保连接一定要好，否则ICM20602_Get_Angle_Plus会突然失控(这也是使用其的弊端)
4.注意如果ADD接了VCC，iic地址是0x69,接GND为0x68
5.如果使用F4，建议把iic延时时间提升,ICM20602_Init里MyI2C_Init最后一个参数就是延时时间
@update:
1.强效减小Z轴零点漂移
2.修复ICM20602_Get_Angle_Plus中角度突变的问题
3.增加INT引脚的使用(如果使用杜邦线连接不好，并且调用函数ICM20602_Get_Angle_Plus会导致四元素计算出错，角度失控)
4.增加角度清0函数
5.合并ICM20602原始数据和角度数据的结构体
6.修复ICM20602_Get_Angle_Plus里的pitch角的万向锁问题。

if you can't display Chinese correctly,please check your encoding mode(please set encoding mode to UTF-8)
*/

/*使用ICm20606的中断引脚示例(example):也可以使用定时器定时读取的方式
ICM20602 MM;
void EXTI2_IRQHandler(void) {
    if (EXTI_GetITStatus(EXTI_Line2) != RESET) {//通过外部中断的方式进行读取
		ICM20602_Get_Angle_Plus(&MM);//读取角度存在结构体MM
        EXTI_ClearITPendingBit(EXTI_Line2);
    }
}
int main(void)
{
	Serial_Init(USART1,115200);//(我自己写的函数,不是函数库自带)
	ICM20602_Init(&hi2c2);//初始化设备(使用INT中断)
	EXTI_init(GPIO_PortSourceGPIOA,GPIO_PinSource2,EXTI_Trigger_Rising,2);//打开外部中断接收ICM20602的中断信号然后读取数据(我自己写的函数,不是函数库自带)
    
	while (1)
	{
        printf("%.2f,%.2f,%.2f\n",MM.pitch,MM.roll,MM.yaw);
	}
}
*/
#define ICM20602_USE_Filter 1//是否使用滤波器(如果你没有我的filter.h那么你设置成1也没有用会报错)
#define ICM20602_USE_SPI 0   //0:IIC 1:SPI,示例给的是软件spi
#define ICM20602_CALIBRATION_LEVEL 2 //软件校准等级(0为最严格，1其次，2最弱)。The 0 is the strictest
#define ICM20602_ADDRESS          0x69//IIC设备地址ADD接了VCC (接GND为0x68)
typedef struct ICM20602
{
	//原始数据
    int16_t AccX;      // X轴加速度原始数据
    int16_t AccY;      // Y轴加速度原始数据
    int16_t AccZ;      // Z轴加速度原始数据
    int16_t GyroX;     // X轴陀螺仪原始数据
    int16_t GyroY;     // Y轴陀螺仪原始数据
    int16_t GyroZ;     // Z轴陀螺仪原始数据
    int16_t rawTemp;   // 温度传感器原始数据
    //返回的角度(欧拉角描述法)
    float yaw;       // 偏航角
    float roll;      // 翻滚角
    float pitch;     // 俯仰角
    float temp;      //实际温度值
    //四元素描述法
    float q0;
    float q1;
    float q2;
    float q3;
}ICM20602;

#ifdef HAL_I2C_MODULE_ENABLED//如果你没有打开硬件IIC,那么我们将禁止你使用

/////////////////////////常用函数//////////////////////////
void ICM20602_Init(I2C_HandleTypeDef *hi2c,ICM20602* _this);//如果使用SPI，这里可以填NULL
void ICM20602_Get_Angle(ICM20602* this);//互补滤波(适合yaw角低漂移使用，也要调整其中的信任程度)
void ICM20602_Get_Angle_Plus(ICM20602* this);//Madgwick+无万向锁(四元素描述法，需要调整其中的kp，ki，如果相信陀螺仪太多那么就会飘,但是响应快)

/////////////////////////扩展函数//////////////////////////
int8_t ICM20602_SoftCalibrate(uint16_t calibration_samples);//效果极强!!!!!!!!!强力抑制yaw角漂移(缺点:每次上电要保持传感器稳定)
float ICM20602_GetTemp(ICM20602* this);         //读出温度(有bug:晃动传感器温度剧烈变化?)

void ICM20602_Sleep(void);                      //睡眠模式
void ICM20602_Wake(void);                       //唤醒
uint8_t ICM20602_ID(void);                      //读出ID(用于检测是否和设备连接上返回255错误)

#endif

#endif
