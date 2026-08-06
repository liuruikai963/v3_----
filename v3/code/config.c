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

// R50/W45 连续弯与 270° 环岛的无滤波基线参数。
// 运动控制参数（默认值，首次上电或 Flash 参数版本不匹配时使用）
int16  g_mc_straight_cruise_speed = 3300; // 长直道：保留速度，入弯前由道路分类提前降速
int16  g_mc_short_cruise_speed    = 2600; // 直弯过渡速度
int16  g_mc_curve_cruise_speed    = 2600; // 弯道巡航速度
int16  g_mc_aim_row          = 25;   // 近前视：适合连续弯/环岛，减少内切
uint8  g_mc_track_threshold  = 160;  // 出线检测灰度平均值阈值
int16  g_mc_steer_deadzone   = 2;
int16  g_mc_auto_run_timeout = 15;   // 自动巡线超时（秒）
float  g_mc_dev_lpf_alpha    = 1.0f; // 1.0=完全使用本帧偏差，不做时域滤波
float  g_mc_short_threshold  = 0.40f;// 斜率<此值为纯直道
float  g_mc_curve_threshold  = 0.70f;// 斜率≥此值为弯道
int16  g_mc_gyro_kd          = 7;    // 原始角速度阻尼；抑制入弯/出弯甩尾
int16  g_mc_inner_min_speed  = -3000;  // 允许内侧轮最多反转3000

// 直道摄像头转向 PD 默认参数
// Kp: 0.0~200.0  -- 越大回正越猛，过大会高频抖
// Kd: 0.0~500.0  -- 越大抑制晃动越强，过大会迟钝
// MaxOut: 0~10000 -- PD输出上限，防止单侧电机反转过大
// alpha: 1.0=直接使用本次D项（无滤波）；小于1.0才会低通滤波
tag_PD_T g_straight_pd = {
    .fKp = 55.0f,
    .fKd = 50.0f,
    .fMax_Out = 4000.0f,
    .alpha = 1.0f
};

// 短直道摄像头转向 PD 默认参数（暂同直道，后续独立调节）
tag_PD_T g_short_pd = {
    .fKp = 95.0f,        // 短直道转向力度
    .fKd = 85.0f,        // 短直道D项
    .fMax_Out = 5000.0f, // 短直道PD输出上限
    .alpha = 1.0f        // 不滤波
};

// 弯道摄像头转向 PD 默认参数
tag_PD_T g_curve_pd = {
    .fKp = 100.0f,       // 弯道转向力度
    .fKd = 85.0f,        // 弯道D项
    .fMax_Out = 5200.0f, // 弯道PD输出上限
    .alpha = 1.0f        // 不滤波
};
