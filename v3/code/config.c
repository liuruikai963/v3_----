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
int16  g_mc_cruise_speed  = 13;
float  g_mc_k_steer       = 0.25f;
int16  g_mc_curve_slow    = 20;
int16  g_mc_near_rows     = 50;
