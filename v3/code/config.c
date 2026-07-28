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
int16  g_mc_cruise_speed     = 3000; // 基准巡航速度（10000=100%占空比）
int16  g_mc_aim_row          = 30;   // 偏差计算行，OLED 使用 1~70
uint8  g_mc_track_threshold  = 195;  // 出线检测灰度平均值阈值
int16  g_mc_steer_deadzone   = 8;
int16  g_mc_auto_run_timeout = 9;   // 自动巡线超时（秒）
float  g_mc_outer_gain       = 0.5750f;  // 外轮系数（OLED可调，默认0.8）
float  g_mc_inner_gain       = 2.025f;  // 内轮系数（OLED可调，默认1.3）
float  g_mc_dev_lpf_alpha    = 0.5f;   // 偏差低通滤波系数（新数据权重，OLED可调）

// 摄像头转向 PD 默认参数
tag_PD_T g_camera_pd = {
    .fKp = 50.5f,
    .fKd = 95.0f,
    .fMax_Out = 5000.0f,
    .alpha = 0.55f
};
