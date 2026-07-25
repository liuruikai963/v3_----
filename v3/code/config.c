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

// 运动控制参数（默认值，首次上电或 Flash 空白时使用）
int16  g_mc_cruise_speed  = 25;
float  g_mc_k_steer       = 0.85f;
float  g_mc_curve_gain    = 1.4f;
int16  g_mc_out_track_rows = 3;
uint8  g_mc_track_threshold = 80;
int16  g_mc_steer_deadzone = 5;
