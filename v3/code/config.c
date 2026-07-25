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
float  g_mc_k_steer       = 0.45f;
float  g_mc_curve_gain    = 1.1f;
int16  g_mc_out_track_rows = 5;
uint8  g_mc_track_threshold = 170;    // 出线检测像素平均值阈值（默认40）
int16  g_mc_steer_deadzone = 5;
int16  g_mc_auto_run_timeout = 8;   // 自动巡线超时（秒），默认8秒
float  g_mc_curve_speed_coef = 0.7f; // 弯道减速系数，默认0.7（70%）
