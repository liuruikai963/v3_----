/*
 * config.c
 *
 *  Created on: 2026年5月3日
 *      Author: 27277
 *
 *  参数定义顺序与 OLED Drive Tune 菜单一致：
 *     速度/PD 按道路状态排列：直道 → 大减速 → 小减速 → 弯道
 *     通用参数集中放在最前，同类参数（速度/PD）分别归组。
 */

#include "zf_common_headfile.h"
#include "config.h"


tag_IMU_T   imu660_data;
uint8       imu_init_ok = 0;

// 运动控制参数（默认值，首次上电或 Flash 参数版本不匹配时使用）

// ─────────── 通用参数 ───────────
int16  g_mc_aim_row          = 32;    // 近前视
uint8  g_mc_track_threshold  = 150;   // 出线检测灰度平均值阈值
int16  g_mc_steer_deadzone   = 0;     // 转向死区（偏差绝对值小于此值不转）
int16  g_mc_auto_run_timeout = 16;    // 自动巡线超时（秒）
float  g_mc_dev_lpf_alpha    = 1.0f;  // 1.0=完全使用本帧偏差，不做时域滤波
int16  g_mc_gyro_kd          = 7;     // 原始角速度阻尼；抑制入弯/出弯甩尾
int16  g_mc_inner_min_speed  = -5000; // 允许内侧轮最多反转6000（OLED最低可调-6000）
int16  g_mc_curve_row_threshold = 50; // 锁定交点行号≤此值：弯道
int16  g_mc_short_row_threshold = 55; // 锁定交点行号≤此值：减速区（大/小减速）
float  g_mc_launch_seconds      = 0.15f; // 起步加速持续时间（秒，0=关闭），发车等待1s后生效
int16  g_mc_launch_speed        = 4500; // 起步加速速度（期间转向用直道PD）
float  g_mc_no_s_start          = 12.5f; // S弯道可用窗口开始时刻（秒，0~25），含发车等待1s
float  g_mc_no_s_end            = 13.6f; // S弯道可用窗口结束时刻（秒，0~25）；start=0且end=0关闭S弯识别
float  g_mc_force_curve_start   = 2.8f;  // 强制弯道区间开始时刻（秒，0~25，含发车等待1s）；0,0=关闭
float  g_mc_force_curve_end     = 4.5f;  // 强制弯道区间结束时刻（秒，0~25）；区间内全按弯道处理

// ─────────── 巡航速度（直道 → 长直道 → 大减速 → 小减速 → 弯道）───────────
// 范围 -6000~8000，负=基础反转
int16  g_mc_straight_cruise_speed = 4000; // 直道（短直道）：保留速度，入弯前由道路分类提前降速
int16  g_mc_long_straight_cruise_speed = 3200; // 长直道巡航速度（默认复用直道，可独立调节）
int16  g_mc_brake_cruise_speed    = -4800; // 大减速：长直道后进减速区（负=反转减速）
int16  g_mc_short_cruise_speed    = 1300;  // 小减速：直弯过渡速度（0=不主动加速；负=反转减速过渡）
int16  g_mc_curve_cruise_speed    = 3000; // 弯道巡航速度
int16  g_mc_s_curve_cruise_speed  = 4900; // S弯道巡航速度（默认复用弯道，可独立调节）

// ─────────── 转向 PD（直道 → 大减速 → 小减速 → 弯道）───────────
// Kp: 0.0~500.0  -- 越大回正越猛，过大会高频抖
// Kd: 0.0~500.0  -- 越大抑制晃动越强，过大会迟钝
// MaxOut: 0~10000 -- PD输出上限，防止单侧电机反转过大
// alpha: 1.0=直接使用本次D项（无滤波）；小于1.0才会低通滤波

// 直道 PD（短直道使用）
tag_PD_T g_straight_pd = {
    .fKp = 63.0f,       // 直道转向力度
    .fKd = 70.0f,       // 直道D项
    .fMax_Out = 4000.0f, // 直道PD输出上限
    .alpha = 1.0f        // 不滤波
};

// 长直道 PD（默认复用直道参数，可独立调节）
tag_PD_T g_long_pd = {
    .fKp = 60.0f,       // 长直道转向力度
    .fKd = 70.0f,       // 长直道D项
    .fMax_Out = 4000.0f, // 长直道PD输出上限
    .alpha = 1.0f        // 不滤波
};

// 大减速 PD（长直道后进减速区；初始复制小减速PD，后续独立调节）
tag_PD_T g_brake_pd = {
    .fKp = 90.0f,       // 大减速转向力度
    .fKd = 65.0f,       // 大减速D项
    .fMax_Out = 5400.0f, // 大减速PD输出上限
    .alpha = 1.0f        // 不滤波
};

// 小减速 PD（普通直道后进减速区）
tag_PD_T g_short_pd = {
    .fKp = 115.0f,      // 小减速转向力度
    .fKd = 110.0f,      // 小减速D项
    .fMax_Out = 5400.0f, // 小减速PD输出上限
    .alpha = 1.0f        // 不滤波
};

// 弯道 PD
tag_PD_T g_curve_pd = {
    .fKp = 120.0f,      // 弯道转向力度
    .fKd = 120.0f,      // 弯道D项
    .fMax_Out = 5500.0f, // 弯道PD输出上限
    .alpha = 1.0f        // 不滤波
};

// S弯道 PD（默认复用弯道参数，可独立调节）
tag_PD_T g_s_curve_pd = {
    .fKp = 60.0f,       // S弯道转向力度
    .fKd = 100.0f,      // S弯道D项
    .fMax_Out = 5400.0f, // S弯道PD输出上限
    .alpha = 1.0f        // 不滤波
};
