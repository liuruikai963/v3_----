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
int16  g_mc_short_cruise_speed    = 2300; // 直弯过渡：先降速，减小长直道末端甩尾
int16  g_mc_curve_cruise_speed    = 2300; // R50/270° 弯道：限制横摆与外甩
int16  g_mc_aim_row          = 45;   // 中等前视；过远容易在环岛内切，过近又会入弯过迟
uint8  g_mc_track_threshold  = 160;  // 出线检测灰度平均值阈值
int16  g_mc_steer_deadzone   = 2;
int16  g_mc_auto_run_timeout = 15;   // 自动巡线超时（秒）
float  g_mc_dev_lpf_alpha    = 1.0f; // 1.0=完全使用本帧偏差，不做时域滤波
float  g_mc_short_threshold  = 0.30f;// |Slope|<0.20 为直道，较早进入过渡速度
float  g_mc_curve_threshold  = 0.80f;// 长直道入弯提前切换；给减速和转向留出余量
int16  g_mc_gyro_kd          = 7;    // 原始角速度阻尼；抑制入弯/出弯甩尾
int16  g_mc_inner_min_speed  = -1000;  // 内轮保持正转，避免环岛内侧轮反转造成内切

// 直道摄像头转向 PD 默认参数
// Kp: 0.0~200.0  -- 越大回正越猛，过大会高频抖
// Kd: 0.0~500.0  -- 越大抑制晃动越强，过大会迟钝
// MaxOut: 0~10000 -- PD输出上限，防止单侧电机反转过大
// alpha: 1.0=直接使用本次D项（无滤波）；小于1.0才会低通滤波
tag_PD_T g_straight_pd = {
    .fKp = 55.0f,
    .fKd = 50.0f,
    .fMax_Out = 5000.0f,
    .alpha = 1.0f
};

// 短直道摄像头转向 PD 默认参数（暂同直道，后续独立调节）
tag_PD_T g_short_pd = {
    .fKp = 65.0f,        // 偏差35时P=1750，入半圆前不过早把内轮压到下限
    .fKd = 50.0f,        // 无滤波时限制D项，避免入弯偏差突增造成甩尾
    .fMax_Out = 5000.0f,
    .alpha = 1.0f        // 不滤波
};

// 弯道摄像头转向 PD 默认参数
tag_PD_T g_curve_pd = {
    .fKp = 65.0f,        // 实车明显转向不足：偏差35时P=1820，增强R50入弯力度
    .fKd = 50.0f,        // 原始D项低增益，避免偏差35→63过程中突然加深转向
    .fMax_Out = 5000.0f, // 偏差63时P=3276，避免过早限幅削弱深弯转向
    .alpha = 1.0f        // 不滤波
};
