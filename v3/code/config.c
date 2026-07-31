/*
 * config.c
 *
 *  Created on: 2026年5月3日
 *      Author: 27277
 */

#include "zf_common_headfile.h"
#include "config.h"


tag_IMU_T   imu660_data;
uint8       imu_init_ok = 0;

// 运动控制参数（默认值，首次上电或 Flash 参数版本不匹配时使用）
int16  g_mc_straight_cruise_speed = 2700; // 直道巡航速度（10000=100%占空比）
int16  g_mc_curve_cruise_speed    = 1900; // 弯道巡航速度（10000=100%占空比）
int16  g_mc_short_cruise_speed    = 2200; // 短直道巡航速度（暂同直道，后续独立调节）
int16  g_mc_aim_row          = 50;   // 偏差计算行，OLED 使用 1~70
uint8  g_mc_track_threshold  = 150;  // 出线检测灰度平均值阈值
int16  g_mc_steer_deadzone   = 2;
int16  g_mc_auto_run_timeout = 13;   // 自动巡线超时（秒）
float  g_mc_dev_lpf_alpha    = 1.0f;   // 偏差低通滤波系数（新数据权重，OLED可调）
float  g_mc_short_threshold  = 0.15f;  // |中线拟合斜率| < 此值为纯直道
float  g_mc_curve_threshold  = 0.75f;  // |中线拟合斜率| ≥ 此值为弯道；中间为短直道
int16  g_mc_gyro_kd          = 2;      // Z轴角速度阻尼系数，越大抑制旋转越强

// 直道摄像头转向 PD 默认参数
// Kp: 0.0~200.0  -- 越大回正越猛，过大会高频抖
// Kd: 0.0~500.0  -- 越大抑制晃动越强，过大会迟钝
// MaxOut: 0~10000 -- PD输出上限，防止单侧电机反转过大
// alpha: 0.0~1.0 -- D项低通滤波，越大越平滑
tag_PD_T g_straight_pd = {
    .fKp = 60.0f,
    .fKd = 90.0f,
    .fMax_Out = 5000.0f,
    .alpha = 0.95f
};

// 短直道摄像头转向 PD 默认参数（暂同直道，后续独立调节）
tag_PD_T g_short_pd = {
    .fKp = 60.0f,        // Kp: 0.0~200.0
    .fKd = 90.0f,        // Kd: 0.0~500.0
    .fMax_Out = 5000.0f,// MaxOut: 0~10000
    .alpha = 0.95f       // alpha: 0.0~1.0
};

// 弯道摄像头转向 PD 默认参数
tag_PD_T g_curve_pd = {
    .fKp = 65.0f,        // Kp: 0.0~200.0
    .fKd = 90.0f,        // Kd: 0.0~500.0
    .fMax_Out = 4000.0f,// MaxOut: 0~10000
    .alpha = 0.95f       // alpha: 0.0~1.0
};
