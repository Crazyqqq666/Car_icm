#include "ICM20602.h"
#include "math.h"
#include "stdlib.h"
#include "filter.h" //滤波器
#include "stdio.h"


#ifdef HAL_I2C_MODULE_ENABLED // 如果你没有打开硬件IIC,那么我们将禁止你使用

static I2C_HandleTypeDef *ICM20602_I2C = NULL;
void icm20602_write_reg(uint8_t reg, uint8_t data)
{
#ifdef HAL_I2C_MODULE_ENABLED // 如果你没有打开硬件IIC,那么我们将禁止你使用
    uint8_t tmpdata = data;
    // HAL_I2C_Master_Transmit(&hi2c1,reg,&tmpdata,1,1000);
    HAL_I2C_Mem_Write(ICM20602_I2C, ICM20602_ADDRESS << 1, reg, I2C_MEMADD_SIZE_8BIT, &tmpdata, 1, 200);
#endif
}

static uint8_t icm20602_read_reg(uint8_t reg)
{
    uint8_t tmpdata = 0;
#ifdef HAL_I2C_MODULE_ENABLED // 如果你没有打开硬件IIC,那么我们将禁止你使用
    // HAL_I2C_Master_Receive(&hi2c1,reg,&tmpdata,1,1000);
    HAL_I2C_Mem_Read(ICM20602_I2C, ICM20602_ADDRESS << 1, reg, I2C_MEMADD_SIZE_8BIT, &tmpdata, 1, 200);
#endif
    return tmpdata;
}

static void icm20602_read_reg_continue(uint8_t reg, uint8_t len, uint8_t *Data)
{
#ifdef HAL_I2C_MODULE_ENABLED // 如果你没有打开硬件IIC,那么我们将禁止你使用
    // HAL_I2C_Master_Receive(&hi2c1,reg,&tmpdata,1,1000);
    HAL_I2C_Mem_Read(ICM20602_I2C, ICM20602_ADDRESS << 1, reg, I2C_MEMADD_SIZE_8BIT, Data, len, 200);
#endif
}

//////////////////////////////////////(用户访问)以下为方便移植的接口///////////////////////////////////////////////////////
#define ICM20602_DELAY_MS(ms) HAL_Delay(ms) // 可以替换为你的Delay函数
#if ICM20602_USE_SPI
#define ICM20602WRITE_REG(reg, data)                 MySPI_WriteReg(reg, data)                // 可以替换为你的硬件spi写寄存器函数
#define ICM20602READ_REG(reg)                        MySPI_ReadReg(reg)                       // 可以替换为你的硬件spi读寄存器函数
#define ICM20602_READ_REG_CONTINUE(reg, len, P_data) MySPI_ReadReg_Continue(reg, len, P_data) // 可以替换为你的硬件连续读写寄存器函数
#else
#define ICM20602WRITE_REG(reg, data)                 icm20602_write_reg(reg, data)                // 可以替换为你的写寄存器函数
#define ICM20602READ_REG(reg)                        icm20602_read_reg(reg)                       // 可以替换为你的读寄存器函数
#define ICM20602_READ_REG_CONTINUE(reg, len, P_data) icm20602_read_reg_continue(reg, len, P_data) // 可以替换为你的连续读写寄存器函数
#endif
//////////////////////////////////////(用户访问)以上为方便移植的接口///////////////////////////////////////////////////////

//////////ICM20602 寄存器地址///////////////
#define ICM20602_SELF_TEST_X_GYRO   0x00
#define ICM20602_SELF_TEST_Y_GYRO   0x01
#define ICM20602_SELF_TEST_Z_GYRO   0x02
#define ICM20602_SELF_TEST_X_ACCEL  0x0D
#define ICM20602_SELF_TEST_Y_ACCEL  0x0E
#define ICM20602_SELF_TEST_Z_ACCEL  0x0F
#define ICM20602_XG_OFFSET_H        0x13
#define ICM20602_XG_OFFSET_L        0x14
#define ICM20602_YG_OFFSET_H        0x15
#define ICM20602_YG_OFFSET_L        0x16
#define ICM20602_ZG_OFFSET_H        0x17
#define ICM20602_ZG_OFFSET_L        0x18
#define ICM20602_SMPLRT_DIV         0x19
#define ICM20602_CONFIG             0x1A
#define ICM20602_GYRO_CONFIG        0x1B
#define ICM20602_ACCEL_CONFIG       0x1C
#define ICM20602_ACCEL_CONFIG2      0x1D
#define ICM20602_LP_MODE_CFG        0x1E
#define ICM20602_ACCEL_WOM_THR      0x1F
#define ICM20602_FIFO_EN            0x23
#define ICM20602_I2C_MST_CTRL       0x24
#define ICM20602_I2C_SLV0_ADDR      0x25
#define ICM20602_I2C_SLV0_REG       0x26
#define ICM20602_I2C_SLV0_CTRL      0x27
#define ICM20602_I2C_SLV1_ADDR      0x28
#define ICM20602_I2C_SLV1_REG       0x29
#define ICM20602_I2C_SLV1_CTRL      0x2A
#define ICM20602_I2C_SLV2_ADDR      0x2B
#define ICM20602_I2C_SLV2_REG       0x2C
#define ICM20602_I2C_SLV2_CTRL      0x2D
#define ICM20602_I2C_SLV3_ADDR      0x2E
#define ICM20602_I2C_SLV3_REG       0x2F
#define ICM20602_I2C_SLV3_CTRL      0x30
#define ICM20602_I2C_SLV4_ADDR      0x31
#define ICM20602_I2C_SLV4_REG       0x32
#define ICM20602_I2C_SLV4_DO        0x33
#define ICM20602_I2C_SLV4_CTRL      0x34
#define ICM20602_I2C_SLV4_DI        0x35
#define ICM20602_I2C_MST_STATUS     0x36
#define ICM20602_INT_PIN_CFG        0x37
#define ICM20602_INT_ENABLE         0x38
#define ICM20602_INT_STATUS         0x3A
#define ICM20602_ACCEL_XOUT_H       0x3B
#define ICM20602_ACCEL_XOUT_L       0x3C
#define ICM20602_ACCEL_YOUT_H       0x3D
#define ICM20602_ACCEL_YOUT_L       0x3E
#define ICM20602_ACCEL_ZOUT_H       0x3F
#define ICM20602_ACCEL_ZOUT_L       0x40
#define ICM20602_TEMP_OUT_H         0x41
#define ICM20602_TEMP_OUT_L         0x42
#define ICM20602_GYRO_XOUT_H        0x43
#define ICM20602_GYRO_XOUT_L        0x44
#define ICM20602_GYRO_YOUT_H        0x45
#define ICM20602_GYRO_YOUT_L        0x46
#define ICM20602_GYRO_ZOUT_H        0x47
#define ICM20602_GYRO_ZOUT_L        0x48
#define ICM20602_I2C_SLV0_DO        0x63
#define ICM20602_I2C_SLV1_DO        0x64
#define ICM20602_I2C_SLV2_DO        0x65
#define ICM20602_I2C_SLV3_DO        0x66
#define ICM20602_I2C_MST_DELAY_CTRL 0x67
#define ICM20602_SIGNAL_PATH_RESET  0x68
#define ICM20602_USER_CTRL          0x6A
#define ICM20602_PWR_MGMT_1         0x6B
#define ICM20602_PWR_MGMT_2         0x6C
#define ICM20602_FIFO_COUNTH        0x72
#define ICM20602_FIFO_COUNTL        0x73
#define ICM20602_FIFO_R_W           0x74
#define ICM20602_WHO_AM_I           0x75
#define ICM20602_XA_OFFSET_H        0x77
#define ICM20602_XA_OFFSET_L        0x78
#define ICM20602_YA_OFFSET_H        0x7A
#define ICM20602_YA_OFFSET_L        0x7B
#define ICM20602_ZA_OFFSET_H        0x7D
#define ICM20602_ZA_OFFSET_L        0x7E
////////////////////////////////////////

typedef enum {             // 传感器的数字低通滤波器(DLPF)设置
    ICM_DLPF_250Hz = 0x00, // 250Hz带宽
    ICM_DLPF_176Hz,        // 176Hz带宽
    ICM_DLPF_92Hz,         // 92Hz带宽
    ICM_DLPF_41Hz,         // 41Hz带宽
    ICM_DLPF_20Hz,         // 20Hz带宽
    ICM_DLPF_10Hz,         // 10Hz带宽
    ICM_DLPF_5Hz,          // 5Hz带宽
} ICM_DLPFTypeDef;

typedef enum {               // 传感器陀螺仪测量范围
    ICM_GYRO_250DPS  = 0x00, // ±250°/秒
    ICM_GYRO_500DPS  = 0x08, // ±500°/秒
    ICM_GYRO_1000DPS = 0x10, // ±1000°/秒
    ICM_GYRO_2000DPS = 0x18, // ±2000°/秒
} ICM_GYROConfigTypeDef;

typedef enum {            // 传感器加速度测量范围
    ICM_ACCEL_2G  = 0x00, // ±2g
    ICM_ACCEL_4G  = 0x08, // ±4g
    ICM_ACCEL_8G  = 0x10, // ±8g
    ICM_ACCEL_16G = 0x18, // ±16g
} ICM_ACCELConfigTypeDef;

typedef enum {                // FIFO缓冲区使能配置
    ICM_FIFO_DISABLE  = 0x00, // 禁用FIFO
    ICM_FIFO_TEMP     = 0x01, // 温度数据
    ICM_FIFO_GYRO_X   = 0x02, // X轴陀螺仪数据
    ICM_FIFO_GYRO_Y   = 0x04, // Y轴陀螺仪数据
    ICM_FIFO_GYRO_Z   = 0x08, // Z轴陀螺仪数据
    ICM_FIFO_ACCEL    = 0x10, // 加速度计数据
    ICM_FIFO_EXT_SYNC = 0x20, // 外部同步数据
    ICM_FIFO_ALL_GYRO = 0x0E, // 所有陀螺仪轴
    ICM_FIFO_ALL      = 0x3F, // 所有数据
} ICM_FIFOENTypeDef;

typedef enum {                 // 中断使能配置
    ICM_INT_DISABLE    = 0x00, // 禁用中断
    ICM_INT_DATA_RDY   = 0x01, // 数据就绪中断
    ICM_INT_FIFO_OFLOW = 0x02, // FIFO溢出中断
    ICM_INT_I2C_MST    = 0x04, // I2C主模式中断
    ICM_INT_PLL_RDY    = 0x08, // PLL就绪中断
    ICM_INT_DMP        = 0x10, // DMP中断
    ICM_INT_WOM        = 0x40, // 运动唤醒中断
} ICM_INTENTypeDef;

typedef enum {                // 时钟源选择
    ICM_CLK_INTERNAL  = 0x00, // 内部振荡器
    ICM_CLK_PLL_XGYRO = 0x01, // X轴陀螺仪PLL
    ICM_CLK_PLL_YGYRO = 0x02, // Y轴陀螺仪PLL
    ICM_CLK_PLL_ZGYRO = 0x03, // Z轴陀螺仪PLL
    ICM_CLK_EXT_32K   = 0x04, // 外部32.768kHz时钟
    ICM_CLK_EXT_19M   = 0x05, // 外部19.2MHz时钟
} ICM_ClockSourceTypeDef;

typedef struct
{
    uint16_t SMPLRT_Rate;            // 采样率(Hz)
    ICM_DLPFTypeDef DLPF_CFG;        // 数字低通滤波器配置
    ICM_GYROConfigTypeDef GYRO_FS;   // 陀螺仪满量程范围
    ICM_ACCELConfigTypeDef ACCEL_FS; // 加速度计满量程范围
    ICM_FIFOENTypeDef FIFO_EN;       // FIFO使能配置
    ICM_INTENTypeDef INT_EN;         // 中断使能配置
    ICM_ClockSourceTypeDef CLKSEL;   // 时钟源选择
} ICM20602_I2C_InitTypeDef;

/////////////////////////////////////////////////////////////////////////////////////////////////////
static uint8_t original_config;                                   // 用于保存之前你的寄存器配置
static float icm20602_dt;                                         // 采样时间间隔(s)
static int16_t gyro_zero_x = 0, gyro_zero_y = 0, gyro_zero_z = 0; // 软件校准专用
static int16_t acc_zero_x = 0, acc_zero_y = 0, acc_zero_z = 0;    // 软件校准专用

static float gyroScale;                                  // 角速度量程缩放因子
static float accelScale;                                 // 加速度计量程缩放因子
#if ICM20602_USE_Filter                                  // 如果你使用了PT2滤波器
pt2Filter_t pt2_filter_x, pt2_filter_y, pt2_filter_z;    // 对加速度计的三个轴使用PT2低通滤波器
pt2Filter_t pt2_filter_gx, pt2_filter_gy, pt2_filter_gz; // 对角速度计的三个轴使用PT2低通滤波器
#endif

static void ICM20602_GetRaw_Data(ICM20602 *this)
{
    // 连续读取寄存器代码(快)!!!使用了这里单个读取寄存器代码就注释掉
    static uint8_t temp_buffer[14];
    ICM20602_READ_REG_CONTINUE(ICM20602_ACCEL_XOUT_H, 14, temp_buffer); // iic连续读取寄存器数据
    this->AccX    = ((int16_t)temp_buffer[0] << 8) | temp_buffer[1];
    this->AccY    = ((int16_t)temp_buffer[2] << 8) | temp_buffer[3];
    this->AccZ    = ((int16_t)temp_buffer[4] << 8) | temp_buffer[5];
    this->rawTemp = ((int16_t)temp_buffer[6] << 8) | temp_buffer[7];
    this->GyroX   = ((int16_t)temp_buffer[8] << 8) | temp_buffer[9];
    this->GyroY   = ((int16_t)temp_buffer[10] << 8) | temp_buffer[11];
    this->GyroZ   = ((int16_t)temp_buffer[12] << 8) | temp_buffer[13];

    this->GyroX = this->GyroX - gyro_zero_x; // 软件校准专用(抑制效果极好)
    this->GyroY = this->GyroY - gyro_zero_y; // 软件校准专用(抑制效果极好)
    this->GyroZ = this->GyroZ - gyro_zero_z; // 软件校准专用(抑制效果极好)

#if ICM20602_USE_Filter // 如果使用了滤波器
    // 滤波器进行滤波
    this->AccX  = (int16_t)pt2FilterApply(&pt2_filter_x, this->AccX);
    this->AccY  = (int16_t)pt2FilterApply(&pt2_filter_y, this->AccY);
    this->AccZ  = (int16_t)pt2FilterApply(&pt2_filter_z, this->AccZ);
    this->GyroX = (int16_t)pt2FilterApply(&pt2_filter_gx, this->GyroX);
    this->GyroY = (int16_t)pt2FilterApply(&pt2_filter_gy, this->GyroY);
    this->GyroZ = (int16_t)pt2FilterApply(&pt2_filter_gz, this->GyroZ);
#endif
}

static void ICM20602_Reg_init(ICM20602_I2C_InitTypeDef *this)
{
    float temp_acc_scale;  // 比例因子(加速度)
    float temp_groy_scale; // 比例因子(角速度)
    // 角速度量程250°/s→131，500°/s→65.5，1000°/s→32.8，2000°/s→16.4
    //  加速度计量程2g→16384，4g→8192，8g→4096，16g→2048
    switch (this->ACCEL_FS) {
        case ICM_ACCEL_2G:
            temp_acc_scale = 16384;
            break;
        case ICM_ACCEL_4G:
            temp_acc_scale = 8192;
            break;
        case ICM_ACCEL_8G:
            temp_acc_scale = 4096;
            break;
        case ICM_ACCEL_16G:
            temp_acc_scale = 2048;
            break;
    }
    switch (this->GYRO_FS) {
        case ICM_GYRO_250DPS:
            temp_groy_scale = 131;
            break;
        case ICM_GYRO_500DPS:
            temp_groy_scale = 65.5;
            break;
        case ICM_GYRO_1000DPS:
            temp_groy_scale = 32.8;
            break;
        case ICM_GYRO_2000DPS:
            temp_groy_scale = 16.4;
            break;
    }
    accelScale = 1.f / temp_acc_scale;
    gyroScale  = 0.0174533f / temp_groy_scale;
    ICM20602WRITE_REG(ICM20602_PWR_MGMT_1, 0x80); // 复位寄存器
    ICM20602_DELAY_MS(100);
    uint16_t input;
    ICM20602WRITE_REG(ICM20602_PWR_MGMT_1, this->CLKSEL); // 配置电源管理寄存器1(唤醒传感器并选择时钟源)
    ICM20602WRITE_REG(ICM20602_PWR_MGMT_2, 0x00);         // 配置电源管理寄存器2(打开所有传感器)

    if (this->SMPLRT_Rate >= 1000) this->SMPLRT_Rate = 1000;
    input = 1000 / this->SMPLRT_Rate - 1;                     // SMPLRT_DIV = 1000/SMPLRT_Rate -1
    ICM20602WRITE_REG(ICM20602_SMPLRT_DIV, input);            // 配置采样率分频器
    ICM20602WRITE_REG(ICM20602_GYRO_CONFIG, this->GYRO_FS);   // 配置陀螺仪配置寄存器
    ICM20602WRITE_REG(ICM20602_ACCEL_CONFIG, this->ACCEL_FS); // 配置加速度计配置寄存器
    ICM20602WRITE_REG(ICM20602_CONFIG, this->DLPF_CFG);       // 配置配置寄存器(包含DLPF设置)
    ICM20602WRITE_REG(ICM20602_INT_ENABLE, this->INT_EN);     // 配置中断使能寄存器
    ICM20602WRITE_REG(ICM20602_INT_PIN_CFG, 0x00);            // 配置中断引脚配置寄存器 (使用默认值:推挽+50us的波+触发中断为高电平)
    ICM20602WRITE_REG(ICM20602_FIFO_EN, this->FIFO_EN);       // 配置FIFO使能寄存器
}
/////////////////////////////////////////////////////////////////////////////////////////////////

void ICM20602_Init(I2C_HandleTypeDef *hi2c, ICM20602 *_this)
{
    _this->q0 = 1.0f;
    _this->q1 = 0.0f;
    _this->q2 = 0.0f;
    _this->q3 = 0.0f;
#if ICM20602_USE_SPI
    MySPI_Init(); // 里面没有初始化引脚，记得在CubeMX里初始化
#else
    ICM20602_I2C = hi2c;
#endif
    ICM20602_I2C_InitTypeDef ICM20602_InitStruct;
    ICM20602_InitStruct.SMPLRT_Rate = 200;              // 采样率!!(挡位选择1K/(1,2,3,4,5))
    ICM20602_InitStruct.DLPF_CFG    = ICM_DLPF_41Hz;    // 低通滤波
    ICM20602_InitStruct.GYRO_FS     = ICM_GYRO_2000DPS; // 陀螺仪量程°/秒
    ICM20602_InitStruct.ACCEL_FS    = ICM_ACCEL_8G;     // 加速度计量程g
    ICM20602_InitStruct.FIFO_EN     = ICM_FIFO_DISABLE; // FIFO数据缓冲
    ICM20602_InitStruct.INT_EN      = ICM_INT_DATA_RDY; // 中断配置
    ICM20602_InitStruct.CLKSEL      = ICM_CLK_INTERNAL; // 时钟源
    ICM20602_Reg_init(&ICM20602_InitStruct);
    icm20602_dt = 1.f / (float)ICM20602_InitStruct.SMPLRT_Rate;         // 设置采样率转化为S
    ICM20602_DELAY_MS(300);                                             // 等待传感器初始化完成
#if ICM20602_USE_Filter                                                 // 如果你使用了滤波器
    pt2FilterInit(&pt2_filter_x, 20, ICM20602_InitStruct.SMPLRT_Rate);  // 初始化滤波器
    pt2FilterInit(&pt2_filter_y, 20, ICM20602_InitStruct.SMPLRT_Rate);  // 初始化滤波器
    pt2FilterInit(&pt2_filter_z, 20, ICM20602_InitStruct.SMPLRT_Rate);  // 初始化滤波器
    pt2FilterInit(&pt2_filter_gx, 15, ICM20602_InitStruct.SMPLRT_Rate); // 初始化滤波器
    pt2FilterInit(&pt2_filter_gy, 15, ICM20602_InitStruct.SMPLRT_Rate); // 初始化滤波器
    pt2FilterInit(&pt2_filter_gz, 15, ICM20602_InitStruct.SMPLRT_Rate); // 初始化滤波器
#endif
    //    ICM20602_CalibrateGyroZ(512);//硬件自动校准(可选),调用一次以后即可不再调用，会写入硬件里面
    ICM20602_SoftCalibrate(512); // 软件校准(可选)
}

void ICM20602_Get_Angle(ICM20602 *this)
{
    float Ax, Ay, Az;
    float Gx, Gy, Gz;
    ICM20602_GetRaw_Data(this);
    // 读取加速度计数据
    Ax = this->AccX * accelScale; // 假设加速度计量程为±2g
    Ay = this->AccY * accelScale;
    Az = this->AccZ * accelScale;
    // 读取陀螺仪数据
    Gx = this->GyroX * gyroScale * icm20602_dt;
    Gy = this->GyroY * gyroScale * icm20602_dt;
    Gz = this->GyroZ * gyroScale * icm20602_dt;

    // 计算加速度的绝对值
    float absAcc = sqrt(Ax * Ax + Ay * Ay + Az * Az);
    // ACC_abs = absAcc;
    //  动态调整权重
    float weight;
    if (absAcc > 1.2) {
        // 快速运动或剧烈振动状态，减小加速度计权重
        weight = 0.8f;
    } else {
        // 正常运动状态，强烈信任加速度计
        weight = 0.98f;
    }

    static float Gyroscope_roll  = 0.0f;
    static float Gyroscope_pitch = 0.0f;
    Gyroscope_roll += Gy;
    Gyroscope_pitch += Gx;
    this->roll  = weight * atan2(Ay, Az) / 3.1415926f * 180.f + (1 - weight) * Gyroscope_roll;
    this->pitch = -(weight * atan2(Ax, Az) / 3.1415926f * 180.f + (1 - weight) * Gyroscope_pitch);
    this->yaw += Gz * 57.2958f;
    // ICM20602READ_REG(ICM20602_INT_STATUS);//读取中断寄存器，自动清除标志位
}

#define ICM20602_INTEGRAL_LIMIT 0.5f
// 快速平方根倒数算法
static inline float invSqrt(float x)
{
    float halfx = 0.5f * x;
    float y     = x;
    long i      = *(long *)&y;
    i           = 0x5f3759df - (i >> 1);
    y           = *(float *)&i;
    y           = y * (1.5f - (halfx * y * y)); // 一次牛顿迭代
    return y;
}
static float constrain(float value, float min_val, float max_val)
{
    if (value < min_val)
        return min_val;
    else if (value > max_val)
        return max_val;
    else
        return value;
}
void ICM20602_Get_Angle_Plus(ICM20602 *this)
{
    static float Kp, Ki;
    static float integralX = 0.0f, integralY = 0.0f, integralZ = 0.0f;

    // 读取原始数据
    ICM20602_GetRaw_Data(this);

    // 转换为物理量
    float ax = (float)this->AccX * accelScale;
    float ay = (float)this->AccY * accelScale;
    float az = (float)this->AccZ * accelScale;
    float gx = (float)this->GyroX * gyroScale;
    float gy = (float)this->GyroY * gyroScale;
    float gz = (float)this->GyroZ * gyroScale;

    // 加速度幅值（用于自适应增益）
    float accMag = ax * ax + ay * ay + az * az;
    // 值越大越相信加速度计
    Kp = 0.08f;
    Ki = 0.00001f;
    //	Kp = 0.1f;
    //	Ki = 0.00001f;
    // 加速度计有效时校正姿态
    if (accMag > 0.01f) {
        float recipNorm = invSqrt(accMag);
        ax *= recipNorm;
        ay *= recipNorm;
        az *= recipNorm;

        // 计算重力方向误差
        float vx = 2.0f * (this->q1 * this->q3 - this->q0 * this->q2);
        float vy = 2.0f * (this->q0 * this->q1 + this->q2 * this->q3);
        float vz = this->q0 * this->q0 - this->q1 * this->q1 - this->q2 * this->q2 + this->q3 * this->q3;

        float ex = ay * vz - az * vy;
        float ey = az * vx - ax * vz;
        float ez = ax * vy - ay * vx;

        // 积分项校正
        if (Ki > 0.0f) {
            integralX += ex * icm20602_dt;
            integralY += ey * icm20602_dt;
            integralZ += ez * icm20602_dt;
            // 积分限幅
            integralX = constrain(integralX, -ICM20602_INTEGRAL_LIMIT, ICM20602_INTEGRAL_LIMIT);
            integralY = constrain(integralY, -ICM20602_INTEGRAL_LIMIT, ICM20602_INTEGRAL_LIMIT);
            integralZ = constrain(integralZ, -ICM20602_INTEGRAL_LIMIT, ICM20602_INTEGRAL_LIMIT);

            gx += Ki * integralX;
            gy += Ki * integralY;
            gz += Ki * integralZ;
        }

        // 比例项校正
        gx += Kp * ex;
        gy += Kp * ey;
        gz += Kp * ez;
    }

    // 四元数更新（核心计算）
    float qDot0 = 0.5f * (-this->q1 * gx - this->q2 * gy - this->q3 * gz);
    float qDot1 = 0.5f * (this->q0 * gx + this->q2 * gz - this->q3 * gy);
    float qDot2 = 0.5f * (this->q0 * gy - this->q1 * gz + this->q3 * gx);
    float qDot3 = 0.5f * (this->q0 * gz + this->q1 * gy - this->q2 * gx);

    this->q0 += qDot0 * icm20602_dt;
    this->q1 += qDot1 * icm20602_dt;
    this->q2 += qDot2 * icm20602_dt;
    this->q3 += qDot3 * icm20602_dt;

    // 四元数归一化
    float norm = invSqrt(this->q0 * this->q0 + this->q1 * this->q1 + this->q2 * this->q2 + this->q3 * this->q3);
    this->q0 *= norm;
    this->q1 *= norm;
    this->q2 *= norm;
    this->q3 *= norm;

    // 计算欧拉角（四元数转欧拉角核心）
    this->pitch        = atan2f(2.0f * (this->q0 * this->q1 + this->q2 * this->q3), 1.0f - 2.0f * (this->q1 * this->q1 + this->q2 * this->q2)) * 57.29578f;
    this->roll       = asinf(2.0f * (this->q0 * this->q2 - this->q3 * this->q1)) * 57.29578f;
    float current_yaw = atan2f(2.0f * (this->q0 * this->q3 + this->q1 * this->q2), 1.0f - 2.0f * (this->q2 * this->q2 + this->q3 * this->q3)) * 57.29578f;

    // this->yaw = current_yaw;
    // 角度无限叠加(如果不需要则注释下面这里然后打开上面这个注释,这样就是0~180)
    static float unwrapped_yaw = 0.0f;
    static float last_yaw      = 0.0f;
    static uint8_t first_run   = 1;
    if (first_run) {
        unwrapped_yaw = current_yaw;
        last_yaw      = current_yaw;
        first_run     = 0;
    } else {
        float diff = current_yaw - last_yaw;

        if (diff > 180.0f) {
            diff -= 360.0f;
        } else if (diff < -180.0f) {
            diff += 360.0f;
        }
        unwrapped_yaw += diff;
        last_yaw = current_yaw;
    }

    this->yaw = unwrapped_yaw; // 输出连续yaw角
}

////////////////////////////////////////////////////////////////////////////////////////////////
float ICM20602_GetTemp(ICM20602 *this)
{
    // static float raw_temp_buffer_slider[9];//滑动窗口滤波数组
    float temperature;
    // temperature = ICM20602_slidingWindowFilter(raw_temp_buffer_slider,9,(float)raw_temp) / 333.87f + 21.0f;// 根据数据手册转换为实际温度(单位:摄氏度)
    temperature = this->rawTemp / 333.87f + 21.0f;
    return temperature;
}

int8_t ICM20602_SoftCalibrate(uint16_t calibration_samples)
{
    int32_t accx_sum = 0, accy_sum = 0, accz_sum = 0, gx_sum = 0, gy_sum = 0, gz_sum = 0;
    int16_t accx, accy, accz, GyroX, GyroY, GyroZ;
    uint8_t temp_buffer[14];
    gyro_zero_x = gyro_zero_y = gyro_zero_z = 0;
    ///////////根据X,Y,Z轴的变换规律进行修正/////////
    for (uint16_t i = 0; i < calibration_samples; i++) {
        ICM20602_READ_REG_CONTINUE(ICM20602_ACCEL_XOUT_H, 14, temp_buffer); // iic连续读取寄存器数据
        accx  = ((int16_t)temp_buffer[0] << 8) | temp_buffer[1];
        accy  = ((int16_t)temp_buffer[2] << 8) | temp_buffer[3];
        accz  = ((int16_t)temp_buffer[4] << 8) | temp_buffer[5];
        GyroX = ((int16_t)temp_buffer[8] << 8) | temp_buffer[9];
        GyroY = ((int16_t)temp_buffer[10] << 8) | temp_buffer[11];
        GyroZ = ((int16_t)temp_buffer[12] << 8) | temp_buffer[13];

        accx_sum += accx;
        accy_sum += accy;
        accz_sum += accz;
        gx_sum += GyroX;
        gy_sum += GyroY;
        gz_sum += GyroZ;
        ICM20602_DELAY_MS(icm20602_dt * 1000); // 要和dt同步
    }
    acc_zero_x  = accx_sum / calibration_samples;
    acc_zero_y  = accy_sum / calibration_samples;
    acc_zero_z  = accz_sum / calibration_samples;
    gyro_zero_x = gx_sum / calibration_samples;
    gyro_zero_y = gy_sum / calibration_samples;
    gyro_zero_z = gz_sum / calibration_samples;

    // 检验检验校准是否成功
    gz_sum = gy_sum = gx_sum = 0;
    for (uint16_t i = 0; i < 100; i++) {
        ICM20602_READ_REG_CONTINUE(ICM20602_ACCEL_XOUT_H, 6, temp_buffer);

        accx  = ((int16_t)temp_buffer[0] << 8) | temp_buffer[1];
        accy  = ((int16_t)temp_buffer[2] << 8) | temp_buffer[3];
        accz  = ((int16_t)temp_buffer[4] << 8) | temp_buffer[5];
        GyroX = ((int16_t)temp_buffer[8] << 8) | temp_buffer[9];
        GyroY = ((int16_t)temp_buffer[10] << 8) | temp_buffer[11];
        GyroZ = ((int16_t)temp_buffer[12] << 8) | temp_buffer[13];
        GyroX = GyroX - gyro_zero_x;
        GyroY = GyroY - gyro_zero_y;
        GyroZ = GyroZ - gyro_zero_z;

        // printf("%d,%d,%d\n",GyroX,GyroY,GyroZ);// 通过串口打印数据(用于检查驱动是否正常)
        gx_sum += GyroX;
        gy_sum += GyroY;
        gz_sum += GyroZ;
        ICM20602_DELAY_MS(icm20602_dt * 1000); // 要和dt同步
    }
    if (abs(gx_sum / 100) >= ICM20602_CALIBRATION_LEVEL || abs(gy_sum / 100) >= ICM20602_CALIBRATION_LEVEL || abs(gz_sum / 100) >= ICM20602_CALIBRATION_LEVEL) {
        return -1; // 校准失败
    }
    //    printf("%d,%d,%d\n",gyro_zero_x,gyro_zero_y,gyro_zero_z);// 通过串口打印数据(用于检查驱动是否正常)
    //    ICM20602_DELAY_MS(2000);//(用于检查驱动是否正常)
    return 0; // 校准成功
}

uint8_t ICM20602_ID(void)
{
    return ICM20602READ_REG(ICM20602_WHO_AM_I);
}

void ICM20602_Sleep(void)
{
    original_config = ICM20602READ_REG(ICM20602_PWR_MGMT_1);
    ICM20602WRITE_REG(ICM20602_PWR_MGMT_1, 0x40); // 进入睡眠
}

void ICM20602_Wake(void)
{
    ICM20602WRITE_REG(ICM20602_PWR_MGMT_1, original_config); // 唤醒
}

#endif
