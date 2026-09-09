/*
 * imu_calculate.c
 * 功能：IMU滤波融合姿态 Roll Pitch Yaw
 */

#include "zf_common_headfile.h"
#include "imu_calculate.h"
#include <math.h>

// 互补滤波系数 0.98=陀螺仪占98% / 加速度计占2%
#define IMU_CALCULATE_ALPHA      (0.98f)
// 弧度转角度系数
#define IMU_CALCULATE_RAD_TO_DEG (57.2957795f)

// 功能：互补滤波姿态结算 dt=采样时间（单位秒）
void imu660_calculate(float dt)
{
    // 1. 读取结构体内的加速度、角速度数据
    float acc_x  = imu660_data.acc_x;
    float acc_y  = imu660_data.acc_y;
    float acc_z  = imu660_data.acc_z;
    float gyro_x = imu660_data.gyro_x;
    float gyro_y = imu660_data.gyro_y;
    float gyro_z = imu660_data.gyro_z;

    if(dt <= 0.0f) return;

    // 2. 加速度计计算倾斜角度（俯仰/横滚）
    float acc_roll  = atan2f(acc_y, acc_z) * IMU_CALCULATE_RAD_TO_DEG;
    float acc_pitch = atan2f(-acc_x, sqrtf(acc_y*acc_y + acc_z*acc_z)) * IMU_CALCULATE_RAD_TO_DEG;

    // 3. 初始化时第一次直接加速度角度作为初始值
    static uint8_t initialized = 0;
    if(!initialized)
    {
        imu660_data.roll  = acc_roll;
        imu660_data.pitch = acc_pitch;
        imu660_data.yaw   = 0.0f;
        initialized = 1;
        return;
    }

    // 4. 陀螺仪积分角度
    float gyro_roll  = imu660_data.roll  + gyro_x * dt;
    float gyro_pitch = imu660_data.pitch + gyro_y * dt;
    float gyro_yaw   = imu660_data.yaw   + gyro_z * dt;

    // ====================== 融合 ======================
    // 互补滤波融合陀螺仪 + 加速度计角度
    // 陀螺仪=动态稳定   加速度计=无漂移
    imu660_data.roll  = IMU_CALCULATE_ALPHA * gyro_roll  + (1-IMU_CALCULATE_ALPHA) * acc_roll;
    imu660_data.pitch = IMU_CALCULATE_ALPHA * gyro_pitch + (1-IMU_CALCULATE_ALPHA) * acc_pitch;

    // Yaw偏航角：只靠陀螺仪积分，加速度无法修正
    imu660_data.yaw = gyro_yaw;
}
