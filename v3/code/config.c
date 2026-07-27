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
int16  g_mc_cruise_speed     = 25;
int16  g_mc_aim_row          = 35;   // 偏差计算行，OLED 使用 1~70
uint8  g_mc_track_threshold  = 170;  // 出线检测灰度平均值阈值
int16  g_mc_steer_deadzone   = 5;
int16  g_mc_auto_run_timeout = 7;    // 自动巡线超时（秒）

// 摄像头转向 PD 默认参数
tag_PD_T g_camera_pd = {
    .fKp = 0.50f,
    .fKd = 0.30f,
    .fMax_Out = 50.0f,
    .alpha = 0.30f
};
