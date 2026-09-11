/*
 * config.h
 *
 *  Created on: 2026年5月3日
 *      Author: 27277
 *
 * 全局变量声明和类型定义
 */

#ifndef CODE_CONFIG_H_
#define CODE_CONFIG_H_

#include "zf_common_headfile.h"
#include "pid.h"

// IMU 数据结构体
typedef struct {
    float acc_x;   // 加速度X
    float acc_y;   // 加速度Y
    float acc_z;   // 加速度Z

    float gyro_x;  // 陀螺仪X
    float gyro_y;  // 陀螺仪Y
    float gyro_z;  // 陀螺仪Z

    float yaw;     // 偏航角
    float roll;    // 翻滚角
    float pitch;   // 俯仰角

} tag_IMU_T;

// 显示相关
extern volatile vuint8 mt9v03x_finish_flag;
extern uint8 mt9v03x_image[MT9V03X_H][MT9V03X_W];
extern uint8 mt9v03x_init_flag;
extern uint8 display_mode;


// IMU
extern tag_IMU_T   imu660_data;
extern uint8       imu_init_ok;

// 运动控制参数（运行时可变，Flash 持久化）
extern int16  g_mc_straight_cruise_speed;
extern int16  g_mc_long_straight_cruise_speed; // 长直道巡航速度（默认复用直道，可独立调节）
extern int16  g_mc_curve_cruise_speed;
extern int16  g_mc_short_cruise_speed;
extern int16  g_mc_brake_cruise_speed;   // 大减速巡航速度（长直道后进减速区使用）
extern int16  g_mc_s_curve_cruise_speed; // S弯道巡航速度（默认复用弯道，可独立调节）
extern int16  g_mc_roundabout_cruise_speed; // 环岛巡航速度（默认复用弯道，可独立调节）
extern int16  g_mc_aim_row;
extern uint8  g_mc_track_threshold;
extern uint8  g_mc_otsu_min;         // 大津法计算阈值下限（默认 100）
extern uint8  g_mc_otsu_max;         // 大津法计算阈值上限（默认 160）
extern int16  g_mc_steer_deadzone;
extern int16  g_mc_auto_run_timeout;
extern float  g_mc_dev_lpf_alpha;
extern int16  g_mc_curve_row_threshold;
extern int16  g_mc_short_row_threshold;
extern float  g_mc_launch_seconds;   // 起步加速持续时间（秒，0=关闭），发车等待1s后生效
extern int16  g_mc_launch_speed;     // 起步加速速度（期间转向用直道PD）
extern float  g_mc_no_s_start;     // S弯道可用窗口开始时刻（秒），含发车等待1s
extern float  g_mc_no_s_end;       // S弯道可用窗口结束时刻（秒）；start=0且end=0关闭S弯识别
extern float  g_mc_force_curve_start; // 强制弯道区间开始时刻（秒），0,0=关闭
extern float  g_mc_force_curve_end;   // 强制弯道区间结束时刻（秒），区间内全按弯道处理
extern int16  g_mc_force_curve_cruise_speed; // 强制弯道专属巡航速度（默认380）
extern int16  g_mc_gyro_kd;
extern tagPID_T g_straight_steer_pid;
extern tagPID_T g_long_steer_pid;            // 长直道PD（默认复用直道，可独立调节）
extern tagPID_T g_short_steer_pid;
extern tagPID_T g_curve_steer_pid;
extern tagPID_T g_roundabout_steer_pid;        // 环岛转向PD（默认与弯道一致，可独立调节）
extern tagPID_T g_brake_steer_pid;           // 大减速PD（长直道后进减速区使用）
// extern tagPID_T g_s_curve_steer_pid;         // S弯道PD（当前不使用，已注释）
extern tagPID_T g_speed_pid;                   // 常规/直道速度PI（参数源，左右两个运行实例共享这套参数）
extern tagPID_T g_curve_speed_pid;             // 弯道专属速度PI（参数源，弯道工况独立调节）
extern tagPID_T g_roundabout_speed_pid;        // 环岛专属速度PI（参数源，环岛工况独立调节）
extern tagPID_T g_launch_speed_pid;            // 起步低速区速度PI（参数源，发车起步区间使用）

// MC 参数 Flash 存储
void mc_param_load_from_flash(void);
void mc_param_save_to_flash(void);

#endif /* CODE_CONFIG_H_ */
