/*
 * Motion Control.c
 *
 * 三轮智能车运动控制模块
 *
 * 核心架构：统一模式切换 + 外部算法模块 + 直弯双 PD + 陀螺仪角速度阻尼。
 *
 * 关键规范：
 *   1. 运动控制模式（MotionControlMode）统一由外部调用 SetMode 切换。
 *      模块内部根据当前模式决定处理哪些环节、是否下发电机。
 *
 *   2. 图像处理（原图、大津法、最长白列搜线）已提取到
 *      General_algorithm.c，Motion Control.c 只负责调用和编排。
 *
 *   3. 真实中线经最小二乘拟合后区分直道/弯道，分别使用独立 Cruise 和 PD。
 *
 *   4. Z 轴角速度以负反馈方式直接加入左右电机差速，用于抑制快速摆动。
 */

#include "Motion Control.h"
#include "config.h"
#include "General_algorithm.h"
#include "motor.h"
#include "Scene_optimization_algorithm.h"
#include "sd_record.h"
#include "my_buzzer.h"

// ─────────── 模块内部运行参数 ───────────
// 这些参数在 config.c / config.h 中有同名全局变量（加 g_mc_ 前缀）。
// 上电时从 Flash 加载 → ApplyParams() 同步到此处。
static int16   g_straight_cruise_speed = 2800; // 直道巡航速度（短直道）
static int16   g_long_straight_cruise_speed = 2800; // 长直道巡航速度（默认复用直道，ApplyParams同步）
static int16   g_short_cruise_speed = 2200;    // 小减速巡航速度（前驱非长直道的减速区）
static int16   g_curve_cruise_speed = 1900;    // 弯道巡航速度
static int16   g_s_curve_cruise_speed = 1900;  // S弯道巡航速度（默认复用弯道，ApplyParams同步）
static int16   g_brake_cruise_speed = 0;       // 大减速巡航速度（长直道后进减速区使用）
static int16   g_aim_row      = 31;    // 偏差计算行号（OLED 显示 1~70，下标 0~69）
static uint8   g_track_threshold = 150;// 出线检测灰度平均值阈值
static int16   g_steer_deadzone = 2;   // 转向死区（偏差绝对值 < 此值不转）
static float   g_dev_lpf_alpha = 1.0f; // 偏差低通滤波系数（新数据权重）
static int16   g_curve_row_threshold = 45; // 交点行号≤此值：弯道（ApplyParams同步）
static int16   g_short_row_threshold = 50; // 交点行号≤此值：减速区；超过→直道
static int16   g_gyro_kd = 6;            // Z轴角速度阻尼系数
static int16   g_inner_min_speed = 0;    // 内侧轮速度下限：负=允许反转幅度，正=最低正转（OLED可调）

// 长直道判定：直道连续帧数 ≥ 此值 → 长直道（宏写死，与上位机默认35一致）
#define MC_LONG_STRAIGHT_FRAMES   35
// 连续直道帧数（跨帧计数；进入减速区/弯道或发车等待期清零）
static int16 g_straight_frame_count = 0;

// ─── 起步加速：发车等待1s后，以固定速度运行 g_launch_ticks 滴答（转向用直道PD）───
static int16   g_launch_speed = 4000;    // 起步加速速度（ApplyParams同步 g_mc_launch_speed）
static int16   g_launch_ticks_total = 200; // 起步加速总滴答数（5ms/滴答，200=1秒，ApplyParams换算）
static int16   g_launch_ticks_left = 0;  // 起步加速剩余滴答数
static uint8   g_launch_active = 0;      // 1=起步加速进行中

// S弯道判定参数（与上位机一致）
#define MC_S_CURVE_CONFIRM_ROWS   4     // 单个拐点：候选反转后连续4行同向 → 确认
#define MC_S_CURVE_MIN_POINTS     2     // 确认拐点数 ≥ 2 → 判为S弯道
// 工作模式（由 SetMode 管理；S弯可用窗口判定依赖当前模式）
static volatile MotionControlMode g_mode = MC_MODE_IDLE;
// 跨帧历史：前两帧是否S弯道（防误判强制用）
static uint8 g_s_prev_frames[2] = {0, 0};
// S弯可用窗口：从进入 Auto Run 起 g_run_ticks 滴答（5ms/滴答）累加，含发车等待1s。
// 运行时刻落在 [start*200, end*200) 区间内才识别S弯；start=0且end=0（或end<=start）关闭S弯识别。
static int32 g_run_ticks = 0;          // Auto Run 运行滴答计数（含发车等待1s）
static uint8 g_s_window_active = 0;    // 1=当前处于S弯可用窗口内（蜂鸣器边沿提示用）
static uint8 g_force_curve_active = 0; // 1=当前处于强制弯道区间内（蜂鸣器边沿提示用）

// S弯可用窗口是否启用：0,0 或 end<=start → 关闭S弯识别
static uint8 mc_s_window_enabled(void)
{
    return (g_mc_no_s_start > 0.0f || g_mc_no_s_end > 0.0f)
        && g_mc_no_s_end > g_mc_no_s_start;
}

// 当前运行时刻是否处于 S 弯可用窗口内（非 Auto Run 如 MONITOR 监视：始终识别S弯）
static uint8 mc_s_window_in(void)
{
    int32 start_tick, end_tick;
    if(g_mode != MC_MODE_AUTO_RUN) return 1;
    if(!mc_s_window_enabled()) return 0;
    start_tick = (int32)(g_mc_no_s_start * 200.0f);
    end_tick   = (int32)(g_mc_no_s_end * 200.0f);
    return (g_run_ticks >= start_tick && g_run_ticks < end_tick);
}

// ─── 强制弯道区间：区间内全按弯道处理（优先于S弯识别与道路分类）───
static uint8 mc_force_curve_enabled(void)
{
    return (g_mc_force_curve_start > 0.0f || g_mc_force_curve_end > 0.0f)
        && g_mc_force_curve_end > g_mc_force_curve_start;
}

// 当前运行时刻是否处于强制弯道区间内（仅 Auto Run 生效）
static uint8 mc_force_curve_in(void)
{
    int32 start_tick, end_tick;
    if(g_mode != MC_MODE_AUTO_RUN) return 0;
    if(!mc_force_curve_enabled()) return 0;
    start_tick = (int32)(g_mc_force_curve_start * 200.0f);
    end_tick   = (int32)(g_mc_force_curve_end * 200.0f);
    return (g_run_ticks >= start_tick && g_run_ticks < end_tick);
}

// ─────────── 图像边缘与中线（公开给 Scene 模块读取）───────────
int16 g_left_edge[MC_IMAGE_H];
int16 g_right_edge[MC_IMAGE_H];
int16 g_center_line[MC_IMAGE_H];
uint8 g_boundary_left[MC_IMAGE_H];     // 1=该行左边界由真实白→黑跳变找到
uint8 g_boundary_right[MC_IMAGE_H];    // 1=该行右边界由真实白→黑跳变找到
int16 g_left_max_white_count;          // 左最长白列长度（供十字拐点限制搜索）
int16 g_right_max_white_count;         // 右最长白列长度

// ─────────── 内部状态变量 ───────────
static int16   g_deviation;            // 偏差一阶低通滤波后的输出值
static int16   g_raw_deviation;        // 未经滤波的原始偏差
static uint8   g_line_valid;           // 1=有赛道（出线检测通过）
static uint8   g_near_avg;             // 近车行的像素平均值（供 Track Test 页显示）
static uint8   g_cross_active;         // 1=十字补线激活（供 Data 页显示）
static int16    g_prestart_ticks;       // 发车前等待滴答（5ms/滴答，200=1秒），>0期间不驱动电机

// IMU 数据与角速度阻尼
static float g_roll, g_pitch, g_yaw;
static float g_gyro_z;                 // 滤波后的 Z 轴角速度
static float g_gyro_output;            // 实际加入电机差速的陀螺仪修正量

// 道路识别与双 PD 输出
static MotionRoadType g_road_type = MC_ROAD_SHORT_STRAIGHT;      // 当前生效的道路类型（决定base速度与PD）
static MotionRoadType g_road_candidate = MC_ROAD_SHORT_STRAIGHT; // 道路候选（历史保留，当前只写不读）
static uint8 g_road_candidate_frames;                      // 候选保持帧数（历史保留，只写不读）
static float g_lock_row = -1.0f;      // 锁定侧的边界拟合线交点行号（-1=无交点/失效）
static uint8 g_lock_side;             // 锁定交点所用边界：0=无，1=小车左侧，2=小车右侧
static float g_pd_output;             // 摄像头PD输出（已含死区处理，未限幅）

// 电机输出缓存
static int16 g_motor_left;   // 左轮最终输出（限幅后，供Data页/记录显示）
static int16 g_motor_right;  // 右轮最终输出

// 工作模式+超时（由 SetMode 管理）
static int16   g_auto_run_timeout = 7;     // 超时秒数（OLED 可调）
static int16   g_auto_run_ticks_left = 0;  // 剩余滴答数（10ms/滴答）
static volatile uint8 g_auto_run_locked;   // 1=超时或出线锁定，需退出重进

// 共享图像缓存（188×70，避免栈溢出）
static uint8 g_processed_image[MC_IMAGE_H][MC_IMAGE_W];  // 滤波前原始图副本（供显示/记录/搜线）
static uint8 g_otsu_threshold = 128;                     // 本帧大津法得到的二值化阈值

// ─────────── 工具函数 ───────────
static int16 clamp_i16(int16 v, int16 lo, int16 hi) {
    return v < lo ? lo : v > hi ? hi : v;
}

static float abs_float(float value) {
    return value < 0.0f ? -value : value;
}

static tag_PD_T *mc_active_pd(void) {
    if (g_road_type == MC_ROAD_S_CURVE) return &g_s_curve_pd;
    if (g_road_type == MC_ROAD_CURVE) return &g_curve_pd;
    if (g_road_type == MC_ROAD_BIG_BRAKE) return &g_brake_pd;
    if (g_road_type == MC_ROAD_SMALL_BRAKE) return &g_short_pd;
    if (g_road_type == MC_ROAD_LONG_STRAIGHT) return &g_long_pd;
    return &g_straight_pd;   // 短直道
}

static void mc_clear_all_pd(void) {
    General_PD_Clear(&g_straight_pd);
    General_PD_Clear(&g_long_pd);
    General_PD_Clear(&g_short_pd);
    General_PD_Clear(&g_curve_pd);
    General_PD_Clear(&g_brake_pd);
    General_PD_Clear(&g_s_curve_pd);
    g_pd_output = 0.0f;
}

/*
 * 立即切换道路类型（每帧按斜率调用）。
 * 类型变化时清空旧道路 PD 的 D 项历史，避免切换瞬间电机突变。
 */
static void mc_force_road_type(MotionRoadType road_type) {
    if (road_type != g_road_type) {
        tag_PD_T *prev_pd = mc_active_pd();   // 切换前的 PD 对象
        g_road_type = road_type;
        // 道路类型变化：按 PD 对象是否变化决定是否清新控制器的 D 项历史，
        // 避免输出突变。短直道↔长直道现在使用不同 PD 对象（g_straight_pd/g_long_pd），切换同样清 D。
        if (mc_active_pd() != prev_pd) {
            General_PD_Clear(mc_active_pd()); // 新控制器不继承旧道路的D项历史
            g_pd_output = 0.0f;
        }
    }
    g_road_candidate = g_road_type;
    g_road_candidate_frames = 0;
}

// 拟合点不足时保留当前道路与Slope。
static void mc_cancel_road_candidate(void) {
    g_road_candidate = g_road_type;
    g_road_candidate_frames = 0;
}

/**
 * 对一条边界（行0~49，共50行）做最小二乘拟合，返回斜率 b（列/行）。
 * 用于直弯判断：斜率越大说明边界越斜，弯道越急。
 */
static float mc_fit_edge_slope(const int16 *edge)
{
    int16 row;
    int32 sum_row = 0, sum_col = 0;
    float average_row, average_col, up = 0.0f, down = 0.0f;
    for(row = 0; row < 50; row++) { sum_row += row; sum_col += edge[row]; }
    /* 与原 regression() 一致：平均值先按整数除法截断。 */
    average_row = (float)(sum_row / 50);
    average_col = (float)(sum_col / 50);
    for(row = 0; row < 50; row++) {
        up += (edge[row] - average_col) * (row - average_row);
        down += (row - average_row) * (row - average_row);
    }
    return down == 0.0f ? 0.0f : up / down;
}

/**
 * 求边界曲线 edge[row] 与拟合直线 (a + b*row) 的第一个交点行号（浮点插值）。
 * 交点行号越小=离车越近=弯道越急。找不到交点返回 -1。
 */
static float mc_first_intersection(const int16 *edge, float a, float b)
{
    int16 row;
    float previous = edge[0] - a;
    if(abs_float(previous) < 0.0001f) return 0.0f;
    for(row = 1; row < MC_IMAGE_H; row++) {
        float current = edge[row] - (a + b * row);
        if(abs_float(current) < 0.0001f) return (float)row;
        if(previous * current < 0.0f)
            return (row - 1) + abs_float(previous) / (abs_float(previous) + abs_float(current));
        previous = current;
    }
    return -1.0f;
}

/**
 * S弯道拐点检测（与上位机 _detect_s_curve_points 完全一致）
 * 逐行比较中线 x 坐标的趋势：
 *   - x 不变的行直接跳过（不参与任何逻辑）
 *   - 趋势反转时标记候选，连续 MC_S_CURVE_CONFIRM_ROWS 行新趋势持续才确认
 *   - 中途变回旧趋势 → 噪点丢弃
 * 返回确认的拐点数（≥ MC_S_CURVE_MIN_POINTS → S弯道）。
 */
static int16 mc_detect_s_curve(void)
{
    int16 row;
    int16 last_trend = 0;       // 0=未确定, 1=增, -1=减
    int16 candidate_row = -1;   // 候选拐点行号
    int16 candidate_trend = 0;  // 候选点的新趋势
    int16 confirm_count = 0;    // 连续匹配候选新趋势的行数
    int16 confirmed = 0;        // 确认拐点数

    for(row = 1; row < MC_IMAGE_H; row++) {
        int16 delta = g_center_line[row] - g_center_line[row - 1];
        int16 trend;
        if(delta > 0)      trend = 1;
        else if(delta < 0) trend = -1;
        else continue;      // x 不变：直接跳过

        if(candidate_row >= 0) {
            // 验证候选点
            if(trend == candidate_trend) {
                confirm_count++;
                if(confirm_count >= MC_S_CURVE_CONFIRM_ROWS) {
                    confirmed++;                    // 确认 S 弯道点
                    last_trend = candidate_trend;
                    candidate_row = -1;
                    candidate_trend = 0;
                    confirm_count = 0;
                }
            } else {
                // 变回旧趋势 → 噪点，丢弃候选
                candidate_row = -1;
                candidate_trend = 0;
                confirm_count = 0;
            }
        } else {
            if(last_trend == 0) {
                last_trend = trend;
            } else if(trend != last_trend) {
                // 趋势反转 → 新候选
                candidate_row = row;
                candidate_trend = trend;
                confirm_count = 0;
            }
        }
    }
    return confirmed;
}

/**
 * 中线断裂检测（与上位机 _check_center_split 一致）
 * 扫描全有效行，任意相邻行 abs(delta)>7 即判定断裂。
 * 十字补线激活时，g_center_line 已是补线后结果，直接扫描即可。
 * 返回：1=断裂，0=无断裂
 */
static uint8 mc_check_center_split(void)
{
    int16 row;
    for(row = 1; row < MC_IMAGE_H; row++) {
        int16 delta = g_center_line[row] - g_center_line[row - 1];
        if(delta > 7 || delta < -7) return 1;
    }
    return 0;
}

/**
 * 直弯判断（交点行号锁定法）：
 *   左右边界各拟合斜率并钳位 → 求与近处偏移13px参考线的交点行号 →
 *   锁定更近一侧（g_lock_side/g_lock_row）→ 按阈值分类：
 *     直道（无交点或交点>减速阈值）→ 按连续帧数拆为 短直道/长直道
 *     减速区（弯道阈值<交点≤减速阈值）→ 按前驱直道计数拆为 小减速/大减速
 *     弯道（交点≤弯道阈值）
 * 调用时机：每帧图像处理完成、出线判定通过之后。
 * 注：发车等待期（g_prestart_ticks>0）道路类型照常判定，但直道帧数不累计。
 */
static void mc_update_road_by_auxiliary_lines(void)
{
    float left_b = mc_fit_edge_slope(g_left_edge);
    float right_b = mc_fit_edge_slope(g_right_edge);
    float left_row, right_row;
    uint8 base_type;   // 0=直道, 1=减速区, 2=弯道
    uint8 is_s_curve;    // 1=本帧按S弯道处理
    uint8 s_curve_forced; // 1=本帧为强制纠正（不计入S历史，强制只使用一次）
    is_s_curve = 0;
    s_curve_forced = 0;

    // ── 强制弯道区间：区间内全按弯道处理（优先于S弯识别与道路分类）──
    //    清空直道帧计数与S历史，避免进出区间时残留状态引发误判。
    if(mc_force_curve_in()) {
        mc_force_road_type(MC_ROAD_CURVE);
        g_straight_frame_count = 0;
        g_s_prev_frames[0] = g_s_prev_frames[1] = 0;
        return;
    }

    if(left_b > -0.35f) left_b = -0.35f; else if(left_b < -1.2f) left_b = -1.2f;
    if(right_b < 0.35f) right_b = 0.35f; else if(right_b > 1.2f) right_b = 1.2f;
    left_row = mc_first_intersection(g_left_edge, g_left_edge[0] - 13.0f, left_b);
    right_row = mc_first_intersection(g_right_edge, g_right_edge[0] + 13.0f, right_b);
    if(g_lock_side == 1 && left_row >= 0.0f) g_lock_row = left_row;
    else if(g_lock_side == 2 && right_row >= 0.0f) g_lock_row = right_row;
    else if(left_row < 0.0f && right_row < 0.0f) { g_lock_side = 0; g_lock_row = -1.0f; }
    else if(left_row < 0.0f) { g_lock_side = 2; g_lock_row = right_row; }
    else if(right_row < 0.0f) { g_lock_side = 1; g_lock_row = left_row; }
    else if(left_row <= right_row) { g_lock_side = 1; g_lock_row = left_row; }
    else { g_lock_side = 2; g_lock_row = right_row; }

    if(g_lock_row < 0.0f || g_lock_row > g_short_row_threshold) base_type = 0;
    else if(g_lock_row <= g_curve_row_threshold) base_type = 2;
    else base_type = 1;

    // ── S弯道检测（优先级最高）──
    //   与上位机一致：拐点数≥2 且无中线断裂 → S弯道；前两帧S + 当前减速区/十字补线 → 强制S
    //   中线断裂仅废除正常S弯道，不影响强制S弯道。
    //   仅当当前运行时刻处于 S 弯可用窗口内才识别S弯（窗口外/关闭时不识别且不累计S历史）。
    if(!mc_s_window_in()) {
        g_s_prev_frames[0] = g_s_prev_frames[1] = 0;
    } else if(!g_cross_active) {
        uint8 split_detected = mc_check_center_split();
        if(mc_detect_s_curve() >= MC_S_CURVE_MIN_POINTS && !split_detected) is_s_curve = 1;
        else if(base_type == 1 && g_s_prev_frames[0] && g_s_prev_frames[1]) {
            is_s_curve = 1;   // 防误判：连续两帧S之后出现减速区 → 强制S（不受断裂影响）
            s_curve_forced = 1;
        }
    } else if(g_s_prev_frames[0] && g_s_prev_frames[1]) {
        is_s_curve = 1;   // 防误判：连续两帧S之后出现十字补线 → 强制S（不受断裂影响）
        s_curve_forced = 1;
    }
    // 跨帧历史移位：强制帧不计入S历史（强制只使用一次，避免连锁强制）
    g_s_prev_frames[1] = g_s_prev_frames[0];
    g_s_prev_frames[0] = (uint8)(is_s_curve && !s_curve_forced);

    if(is_s_curve) {
        mc_force_road_type(MC_ROAD_S_CURVE);
        g_straight_frame_count = 0;
        return;
    }

    // 发车等待期：照常判定道路类型，但直道帧数不累计（1s等待不算进长直道）。
    // 起步加速期：强制短直道（转向固定用直道PD），直道帧数同样不累计。
    if(g_prestart_ticks > 0 || g_launch_active) {
        if(g_launch_active) {
            mc_force_road_type(MC_ROAD_SHORT_STRAIGHT);
        } else if(base_type == 0) mc_force_road_type(MC_ROAD_SHORT_STRAIGHT);
        else if(base_type == 1) mc_force_road_type(MC_ROAD_SMALL_BRAKE);
        else mc_force_road_type(MC_ROAD_CURVE);
        return;
    }

    if(base_type == 0) {
        g_straight_frame_count++;
        if(g_straight_frame_count >= MC_LONG_STRAIGHT_FRAMES)
            mc_force_road_type(MC_ROAD_LONG_STRAIGHT);
        else
            mc_force_road_type(MC_ROAD_SHORT_STRAIGHT);
    } else if(base_type == 1) {
        // 减速区：类型由"进入减速区时的前驱状态"决定并在减速区内保持：
        //   前驱长直道   → 大减速（保持到离开减速区）
        //   前驱短直道   → 小减速（保持到离开减速区）
        //   已在减速区   → 保持进入时定的类型
        if(g_road_type != MC_ROAD_BIG_BRAKE && g_road_type != MC_ROAD_SMALL_BRAKE) {
            if(g_straight_frame_count >= MC_LONG_STRAIGHT_FRAMES)
                mc_force_road_type(MC_ROAD_BIG_BRAKE);
            else
                mc_force_road_type(MC_ROAD_SMALL_BRAKE);
        }
        g_straight_frame_count = 0;
    } else {
        mc_force_road_type(MC_ROAD_CURVE);
        g_straight_frame_count = 0;
    }
}

// ─────────── 图像处理流水线 ───────────
/*
 * mc_image_process()
 *
 * 输入：mt9v03x_image（摄像头原始帧，70×188）
 * 输出：g_deviation、g_road_type、g_pd_output
 *
 * 流水线：原图复制 → Otsu 大津阈值 → 最长白列搜线 → 出线判定
 *       → 偏差计算（无滤波）→ 死区处理 → PD 计算
 *
 * 偏差符号约定：
 *   正数 = 车偏左（中线在屏幕右侧）
 *   负数 = 车偏右（中线在屏幕左侧）
 *   0    = 完美居中
 */
static void mc_image_process(void) {
    int16 row, col;
    uint8 cross_repaired;

    // 1) 按需求不使用空间滤波，逐像素复制摄像头原图。
    //    保留独立缓存，避免后续显示/记录与DVP写入互相影响。
    for (row = 0; row < MC_IMAGE_H; row++)
        for (col = 0; col < MC_IMAGE_W; col++)
            g_processed_image[row][col] = mt9v03x_image[row][col];

    // 2) 大津法 — 自适应二值化阈值
    g_otsu_threshold = OtsuMethod(&g_processed_image[0][0],
                                  MC_IMAGE_W, MC_IMAGE_H);

    // 3) 最长白列搜线 — 逐行找左右边界并计算中线，输出到全局数组
    LongestWhiteColumnSearch(&g_processed_image[0][0],
                             MC_IMAGE_W, MC_IMAGE_H,
                             g_otsu_threshold,
                             g_left_edge, g_right_edge,
                             g_center_line,
                             g_boundary_left, g_boundary_right,
                             &g_left_max_white_count,
                             &g_right_max_white_count);

    // 摄像头物理旋转180°，数组左右与小车实际左右相反。
    // 搜线函数 LongestWhiteColumnSearch 已在内部直接按小车视角输出，
    // 无需再交换：g_left_edge=小车左(数组大列号侧)、g_right_edge=小车右(数组小列号侧)。

    // 4) 斜入十字整帧处理（内部按顺序执行判型→通用拐点→交换找拐点→有效性→合并；
    //    无斜入/无效时回退普通十字）+ 十字补线（数据修复层）。
    //    S弯可用窗口内禁止十字补线：跳过十字检测与补线，本帧按普通道路归线，
    //    保证窗口内S弯识别不被十字误判干扰。
    if (mc_s_window_in()) {
        cross_repaired = 0;
    } else {
        DiagonalCrossRepair();
        cross_repaired = CrossLineRepair();
    }

    // 非十字帧：普通弯道归线（十字帧已补线，跳过）
    if (!cross_repaired) {
        BoundaryReturnLineRepair();
    }

    // 5) 出线判定：近车 N 行像素平均值 < 阈值 → 冲出赛道
    {
        uint32 total_pixels = (uint32)MC_OUT_TRACK_ROWS * MC_IMAGE_W;
        uint32 sum = 0;
        for (row = 0; row < MC_OUT_TRACK_ROWS; row++)
            for (col = 0; col < MC_IMAGE_W; col++)
                sum += g_processed_image[row][col];
        uint8 avg = (uint8)(sum / total_pixels);
        g_near_avg = avg;
        g_line_valid = (avg >= g_track_threshold);
    }
    if (!g_line_valid) {
        SDRecord_NotifyControlStop(SD_RECORD_STOP_LINE_LOST);
        mc_clear_all_pd();
        return;
    }

    g_cross_active = cross_repaired;
    mc_update_road_by_auxiliary_lines();

    // 7) 计算偏差（单行）：图像中列(94) - 目标行中线X
    int16 dev_row = g_aim_row - 1;
    if (dev_row < 0) dev_row = 0;
    if (dev_row < MC_IMAGE_H)
        g_raw_deviation = (int16)(MC_IMAGE_W / 2 - g_center_line[dev_row]);

    // 8) DevAlpha=1.0 时完全使用本帧偏差，不做低通滤波。
    g_deviation = (int16)(g_deviation * (1.0f - g_dev_lpf_alpha)
                        + g_raw_deviation * g_dev_lpf_alpha);

    // 9) 使用当前道路对应的PD（只算一次，不在ControlTick重复计算D项）
    {
        int16 pd_error = g_deviation;
        int16 abs_dev = pd_error;
        if (abs_dev < 0) abs_dev = -abs_dev;
        if (abs_dev < g_steer_deadzone) {
            // 死区内清零 PD 全部历史（含 last_error），避免回中瞬间 D 项用
            // "0 - 上次误差" 产生反向冲击（曾见 dev=0 但 pd 非零的帧）。
            General_PD_Clear(mc_active_pd());
            pd_error = 0;
        }
        g_pd_output = General_PD_Calculate(
            mc_active_pd(), (float)pd_error);
    }
}

// ─────────── IMU 采集 ───────────
/*
 * mc_imu_read()
 *
 * 读取 IMU660RA 数据并更新姿态角与滤波后的 Z 轴角速度。
 * 滤波后的 gyro_z 同时用于 Data 页和电机角速度阻尼。
 */
static void mc_imu_read(void) {
    if (!imu_init_ok) return;

    imu660ra_get_gyro();
    imu660ra_get_acc();
    imu660_data.acc_x  = imu660ra_acc_transition(imu660ra_acc_x);
    imu660_data.acc_y  = imu660ra_acc_transition(imu660ra_acc_y);
    imu660_data.acc_z  = imu660ra_acc_transition(imu660ra_acc_z);
    imu660_data.gyro_x = imu660ra_gyro_transition(imu660ra_gyro_x);
    imu660_data.gyro_y = imu660ra_gyro_transition(imu660ra_gyro_y);
    imu660_data.gyro_z = imu660ra_gyro_transition(imu660ra_gyro_z);

    imu660_calculate(0.01f);
    g_roll  = imu660_data.roll;
    g_pitch = imu660_data.pitch;
    g_yaw   = imu660_data.yaw;

    // 不使用滤波，一直用最新原始 Z 轴角速度（响应快，噪声由 GyroKd 与死区兜底）。
    g_gyro_z = imu660_data.gyro_z;

    /*
     * 实测：向右转 gyro_z<0，向左转 gyro_z>0。
     * 负号保证向右转时左轮减速、右轮加速，修正方向与旋转相反。
     */
    g_gyro_output = (float)g_gyro_kd * g_gyro_z;
}

// ─────────── 转向执行 ───────────
/*
 * mc_steering_control()
 *
 * 摄像头PD与陀螺仪阻尼共同计算左右轮差速：
 *
 *    L = cruise + PD_output + gyro_output
 *    R = cruise - PD_output - gyro_output
 *
 *  偏差>0 → PD>0 → L 快 R 慢（可反转）→ 右转修正。
 *  gyro_output 始终反抗当前旋转方向，避免形成正反馈。
 *
 *  仅在 MC_MODE_AUTO_RUN 下实际驱动电机。
 */
static void mc_steering_control(void) {
    int16 base_speed;
    float steer = g_pd_output + g_gyro_output;
    float left_value;
    float right_value;
    float peak;
    int16 left, right;

    if (g_road_type == MC_ROAD_S_CURVE)
        base_speed = g_s_curve_cruise_speed;
    else if (g_road_type == MC_ROAD_CURVE)
        base_speed = g_curve_cruise_speed;
    else if (g_road_type == MC_ROAD_BIG_BRAKE)
        base_speed = g_brake_cruise_speed;
    else if (g_road_type == MC_ROAD_SMALL_BRAKE)
        base_speed = g_short_cruise_speed;
    else if (g_road_type == MC_ROAD_LONG_STRAIGHT)
        base_speed = g_long_straight_cruise_speed;
    else
        base_speed = g_straight_cruise_speed;   // 短直道

    // ── 发车前等待1秒：IMU滤波稳定 + 摄像头热身，不驱动电机 ──
    //  等待结束瞬间启动起步加速（若开启）。
    if (g_prestart_ticks > 0) {
        g_prestart_ticks--;
        g_motor_left = g_motor_right = 0;
        if (g_prestart_ticks == 0 && g_launch_ticks_total > 0) {
            g_launch_active = 1;
            g_launch_ticks_left = g_launch_ticks_total;
        }
        return;
    }

    // ── 丢线保护：停车 + 锁定，必须重新进入 Auto Run 才能再次启动 ──
    if (!g_line_valid) {
        g_auto_run_locked = 1;                 // 锁住巡线
        g_mode = MC_MODE_IDLE;                 // 回到待机
        g_launch_active = 0;                   // 起步加速终止
        g_motor_left = g_motor_right = 0;      // 清电机缓存
        mc_clear_all_pd();                      // 清PD历史（重新入线不带旧D项）
        motor_stop_all();                       // 物理停电机
        return;
    }

    // ── 起步加速：固定速度运行 g_launch_ticks_total 滴答（转向已在分类层强制直道PD）──
    if (g_launch_active) {
        if (g_launch_ticks_left <= 0) {
            g_launch_active = 0;               // 起步加速结束，恢复正常道路控制
        } else {
            g_launch_ticks_left--;
            base_speed = g_launch_speed;
        }
    }

    // ── 限幅基准速度 ──
    // 允许 -6000~8000：负数=基础反转（后退）驱动，配合 steer 差速实现原地/急调头。
    base_speed = clamp_i16(base_speed, -6000, MC_MOTOR_LIMIT);

    // ── 对称差速：PD和陀螺仪结果都允许使单侧电机反转 ──
    left_value  = (float)base_speed + steer;
    right_value = (float)base_speed - steer;

    // ── 等比限幅 ──
    //  当左右电机任一峰值 > MC_MOTOR_LIMIT 时，等比例压缩两者。
    //  保留正负号，因此急弯时内侧电机可以反转。
    peak = abs_float(left_value);
    if (abs_float(right_value) > peak) peak = abs_float(right_value);
    if (peak > (float)MC_MOTOR_LIMIT) {
        left_value  = left_value  * (float)MC_MOTOR_LIMIT / peak;
        right_value = right_value * (float)MC_MOTOR_LIMIT / peak;
    }

    left = (int16)left_value;
    right = (int16)right_value;
    // ── 最终限幅保护（防溢出）：内侧轮按 g_inner_min_speed 限幅 ──
    //  g_inner_min_speed 为负 = 允许内侧轮反转的最大幅度（如 -800），
    //  为正 = 最低正转速度（如 500）。OLED 可调，范围 -5000~7000。
    left  = clamp_i16(left,  g_inner_min_speed, MC_MOTOR_LIMIT);
    right = clamp_i16(right, g_inner_min_speed, MC_MOTOR_LIMIT);

    // ── 保存到全局缓存 ──
    g_motor_left  = left;
    g_motor_right = right;



    // ── 仅 AUTO_RUN 模式下实际输出到电机 ──
    //  MONITOR（Data 页）只计算不输出
    if (g_mode == MC_MODE_AUTO_RUN) {
        motor_set_speed(MOTOR_1, left);
        motor_set_speed(MOTOR_2, right);
    }
}

// ═══════════════════════════════════════════════════════════════
// 公开接口实现
// ═══════════════════════════════════════════════════════════════

/**
 * 模块初始化
 * 依次初始化电机、摄像头（DVP）和 IMU（SPI3），
 * 将内部状态清零、两套PD参数同步到 General_PD 引擎。
 * 调用时机：main() 中外设时钟配置完毕后调用一次。
 */
void MotionControl_Init(void) {
    // ── 外设初始化 ──
    motor_init();                              // 电机 PWM + 方向引脚
    mt9v03x_init();                            // 摄像头 DVP 接口
    imu_init_ok = (imu660ra_init() == 0);      // IMU（SPI3），成功=1
    buzzer_init();                             // 蜂鸣器（禁S解除提示音等）

    // ── 内部状态清零 ──
    g_deviation     = 0;                       // 滤波后偏差
    g_raw_deviation = 0;                       // 原始偏差
    g_line_valid    = 0;                       // 出线标志
    g_roll = g_pitch = g_yaw = 0.0f;           // 姿态角
    g_gyro_z = 0.0f;                           // 陀螺仪 Z 轴
    g_gyro_output = 0.0f;                      // 陀螺仪电机修正量
    g_lock_row = -1.0f;
    g_lock_side = 0;
    g_road_type = MC_ROAD_SHORT_STRAIGHT;      // 启动默认短直道
    g_road_candidate = MC_ROAD_SHORT_STRAIGHT;
    g_road_candidate_frames = 0;
    g_straight_frame_count = 0;                // 连续直道帧数清零
    g_launch_active = 0;                       // 起步加速标志清零
    g_launch_ticks_left = 0;                   // 起步加速剩余滴答清零
    g_run_ticks = 0;                           // Auto Run 运行滴答清零
    g_s_window_active = 0;                     // S弯可用窗口状态清零
    g_force_curve_active = 0;                  // 强制弯道区间状态清零
    g_s_prev_frames[0] = g_s_prev_frames[1] = 0; // S弯道跨帧历史清零
    g_pd_output = 0.0f;
    g_motor_left = g_motor_right = 0;          // 电机输出缓存
    g_mode = MC_MODE_IDLE;                     // 默认待机模式
    g_auto_run_ticks_left = 0;                 // 超时倒计时清零
    g_auto_run_locked = 0;                     // 巡线锁定标志清零

    // ── 两套PD控制器初始化：同步 config.c 参数，清空历史误差 ──
    General_PD_Update(&g_straight_pd,
                      g_straight_pd.fKp, g_straight_pd.fKd,
                      g_straight_pd.alpha, g_straight_pd.fMax_Out);
    General_PD_Update(&g_long_pd,
                      g_long_pd.fKp, g_long_pd.fKd,
                      g_long_pd.alpha, g_long_pd.fMax_Out);
    General_PD_Update(&g_curve_pd,
                      g_curve_pd.fKp, g_curve_pd.fKd,
                      g_curve_pd.alpha, g_curve_pd.fMax_Out);
    General_PD_Update(&g_brake_pd,
                      g_brake_pd.fKp, g_brake_pd.fKd,
                      g_brake_pd.alpha, g_brake_pd.fMax_Out);
    General_PD_Update(&g_s_curve_pd,
                      g_s_curve_pd.fKp, g_s_curve_pd.fKd,
                      g_s_curve_pd.alpha, g_s_curve_pd.fMax_Out);
    mc_clear_all_pd();

    // ── 边界/中线默认居中 ──
    for (int16 i = 0; i < MC_IMAGE_H; i++) {
        g_left_edge[i]  = MC_IMAGE_W / 2;
        g_right_edge[i] = MC_IMAGE_W / 2;
        g_center_line[i] = MC_IMAGE_W / 2;
    }
}

/**
 * 处理摄像头新帧
 * 检测到 DVP 帧完成标志后，执行完整的图像处理流水线。
 * 电机测试模式下跳过，避免帧处理干扰手动控制。
 * 调用时机：main() while(1) 每帧调用一次。
 */
void MotionControl_ProcessFrame(void) {
    if (g_mode == MC_MODE_MOTOR_TEST) return;

    if (mt9v03x_finish_flag) {
        mt9v03x_finish_flag = 0;
        DVP->CR0 &= ~0x01;
//最主要控制处理函数
        mc_image_process();


        DVP->CR0 |= 0x01;
        // DVP已恢复采集后再写SD，避免把写卡时间包含在摄像头关闭区间内。
        SDRecord_OnProcessedFrame();
    }
}

/**
 * 控制节拍（5ms，与 TIM2 定时器周期保持一致）
 * 仅在 AUTO_RUN（自动巡线）和 MONITOR（Data 页静默监视）下执行。
 *   - AUTO_RUN：执行超时倒计数（秒 ÷ 0.005 → 滴答数），超时后停车锁定
 *   - MONITOR：不计时，只计算不驱动
 * 调用时机：TIM2_IRQHandler（定时器中断）。
 */
void MotionControl_ControlTick(void) {
    // 仅做5ms时间戳累加，不在中断内访问SD卡。
    SDRecord_OnControlTick();
    // 蜂鸣器非阻塞响倒计时（任何模式都驱动，便于提示音自动关闭）
    buzzer_tick();
    // ── 仅 AUTO_RUN 和 MONITOR 模式下才进入控制计算 ──
    if (g_mode != MC_MODE_AUTO_RUN && g_mode != MC_MODE_MONITOR) return;

    // ── 超时倒计时：仅 AUTO_RUN 模式计时，MONITOR 不计 ──
    if (g_mode == MC_MODE_AUTO_RUN && g_auto_run_ticks_left > 0) {
        g_auto_run_ticks_left--;                           // 每滴答减 1
        g_run_ticks++;                                     // Auto Run 运行滴答累加（含发车等待）
        // S弯可用窗口边沿提示：进入窗口（解除禁用）与退出窗口各响一次
        uint8 in_window = mc_s_window_in();
        if(in_window && !g_s_window_active) {
            g_s_window_active = 1;
            buzzer_beep_ms(250);
        } else if(!in_window && g_s_window_active) {
            g_s_window_active = 0;
            buzzer_beep_ms(250);
        }
        // 强制弯道区间边沿提示：进入与退出区间各响一次
        uint8 in_force = mc_force_curve_in();
        if(in_force && !g_force_curve_active) {
            g_force_curve_active = 1;
            buzzer_beep_ms(250);
        } else if(!in_force && g_force_curve_active) {
            g_force_curve_active = 0;
            buzzer_beep_ms(250);
        }
        if (g_auto_run_ticks_left == 0) {                  // 时间到
            SDRecord_NotifyControlStop(SD_RECORD_STOP_TIMEOUT);
            g_auto_run_locked = 1;                         // 锁住巡线
            g_mode = MC_MODE_IDLE;                         // 回到待机
            g_motor_left = g_motor_right = 0;              // 清电机缓存
            mc_clear_all_pd();                              // 清PD历史
            motor_stop_all();                               // 物理停电机
            return;
        }
    }

    // ── 读取IMU并计算角速度阻尼 ──
    mc_imu_read();

    // ── 执行转向控制（差速计算 + 限幅，是否驱动电机由模式决定） ──
    mc_steering_control();
}

/**
 * 紧急停止
 * 退出当前模式 → 清超时 → 清锁定 → 停电机 → 清 PD 历史。
 * 调用后模块回到 MC_MODE_IDLE 待机状态。
 */
void MotionControl_Stop(void) {
    g_mode = MC_MODE_IDLE;
    g_auto_run_ticks_left = 0;
    g_auto_run_locked = 0;
    g_motor_left = g_motor_right = 0;
    g_gyro_output = 0.0f;
    mc_clear_all_pd();
    motor_stop_all();
}

/**
 * 电机测试模式下设置两电机 PWM
 * 正数=正转，负数=反转。仅在 MC_MODE_MOTOR_TEST 下有效，
 * 其他模式下调用无效。
 */
void MotionControl_SetMotorTest(int16 left_speed, int16 right_speed) {
    if (g_mode != MC_MODE_MOTOR_TEST) return;
    g_motor_left = clamp_i16(left_speed, -10000, 10000);
    g_motor_right = clamp_i16(right_speed, -10000, 10000);
    motor_set_speed(MOTOR_1, g_motor_left);
    motor_set_speed(MOTOR_2, g_motor_right);
}

/**
 * 统一切换工作模式
 * 在切换到目标模式前先停电机、清两套PD历史、清超时，
 * 防止上一模式的残留状态影响新模式。
 *
 * 切换到 MC_MODE_AUTO_RUN 时自动重置超时倒计时。
 * 切换到 MC_MODE_MONITOR 时不启动定时器（静默监视）。
 */
void MotionControl_SetMode(MotionControlMode mode) {
    if (mode < MC_MODE_IDLE || mode > MC_MODE_MONITOR)
        mode = MC_MODE_IDLE;

    // 切换前停电机 + 清PD历史，避免状态残留
    g_motor_left = g_motor_right = 0;
    motor_stop_all();
    mc_clear_all_pd();
    g_auto_run_ticks_left = 0;

    if (mode == MC_MODE_AUTO_RUN) {
        // 每次重新进入自动巡线都从短直道参数开始，连续直道计数清零。
        g_road_type = MC_ROAD_SHORT_STRAIGHT;
        g_road_candidate = MC_ROAD_SHORT_STRAIGHT;
        g_road_candidate_frames = 0;
        g_straight_frame_count = 0;
        g_launch_active = 0;                    // 起步加速复位（等待结束后重新启动）
        g_launch_ticks_left = 0;
        g_s_prev_frames[0] = g_s_prev_frames[1] = 0; // S弯道跨帧历史清零
        g_lock_side = 0;
        g_lock_row = -1.0f;
        g_prestart_ticks = 200;                         // 发车前等待1秒（200×5ms）
        g_auto_run_ticks_left = g_auto_run_timeout * 200;  // 5ms 滴答，秒→滴答
        g_run_ticks = 0;                        // Auto Run 运行滴答从零开始（含发车等待1s）
        g_s_window_active = 0;                  // S弯可用窗口状态复位
        g_force_curve_active = 0;               // 强制弯道区间状态复位
    }

    g_mode = mode;
}

/**
 * 获取运动控制模块完整运行状态
 * 用于 OLED Data 页、Track Test 页等一次性读取所有数据，
 * 避免外部模块反复调用多个 Getter。传入指针为 NULL 时安全返回。
 */
void MotionControl_GetStatus(MotionControlStatus *status) {
    if (!status) return;

    status->mode             = g_mode;
    status->processed_image  = &g_processed_image[0][0];
    status->deviation        = g_deviation;
    status->roll             = g_roll;
    status->pitch            = g_pitch;
    status->yaw              = g_yaw;
    status->gyro_z           = g_gyro_z;
    status->pd_output        = g_pd_output;
    status->gyro_output      = g_gyro_output;
    status->lock_row         = g_lock_row;
    status->road_type        = g_road_type;
    status->motor_left       = g_motor_left;
    status->motor_right      = g_motor_right;
    status->otsu_threshold   = g_otsu_threshold;
    status->line_valid       = g_line_valid;
    status->near_avg         = g_near_avg;
    status->auto_run_locked  = g_auto_run_locked;
    status->cross_active     = g_cross_active;
    status->diag_state       = g_diag_state;
}

/**
 * 同步 config.c 中的全局参数到模块内部
 * 在 mc_param_load_from_flash() 后调用，所有参数限幅后生效。
 * 覆盖直/弯Cruise、偏差行、TrackTH、死区、超时、双PD和陀螺仪参数。
 */
void MotionControl_ApplyParams(void) {
    g_mc_straight_cruise_speed = clamp_i16(
        g_mc_straight_cruise_speed, -3000, MC_MOTOR_LIMIT);
    g_mc_curve_cruise_speed = clamp_i16(
        g_mc_curve_cruise_speed, -3000, MC_MOTOR_LIMIT);
    g_mc_s_curve_cruise_speed = clamp_i16(
        g_mc_s_curve_cruise_speed, -3000, MC_MOTOR_LIMIT);
    g_mc_short_cruise_speed = clamp_i16(
        g_mc_short_cruise_speed, -3000, MC_MOTOR_LIMIT);
    g_mc_long_straight_cruise_speed = clamp_i16(
        g_mc_long_straight_cruise_speed, -3000, MC_MOTOR_LIMIT);
    g_straight_cruise_speed = g_mc_straight_cruise_speed;
    g_long_straight_cruise_speed = g_mc_long_straight_cruise_speed;
    g_short_cruise_speed = g_mc_short_cruise_speed;
    g_curve_cruise_speed = g_mc_curve_cruise_speed;
    g_s_curve_cruise_speed = g_mc_s_curve_cruise_speed;
    g_mc_brake_cruise_speed = clamp_i16(
        g_mc_brake_cruise_speed, -6000, MC_MOTOR_LIMIT);
    g_brake_cruise_speed = g_mc_brake_cruise_speed;

    g_mc_aim_row = clamp_i16(g_mc_aim_row, 1, MC_IMAGE_H);
    g_aim_row = g_mc_aim_row;

    g_track_threshold = g_mc_track_threshold;

    g_mc_steer_deadzone = clamp_i16(g_mc_steer_deadzone, 0, 20);
    g_steer_deadzone = g_mc_steer_deadzone;

    g_mc_auto_run_timeout = clamp_i16(g_mc_auto_run_timeout, 1, 120);
    g_auto_run_timeout = g_mc_auto_run_timeout;

    if (g_mc_dev_lpf_alpha < 0.0f) g_mc_dev_lpf_alpha = 0.0f;
    if (g_mc_dev_lpf_alpha > 1.0f) g_mc_dev_lpf_alpha = 1.0f;
    g_dev_lpf_alpha = g_mc_dev_lpf_alpha;

    g_mc_curve_row_threshold = clamp_i16(g_mc_curve_row_threshold, 0, MC_IMAGE_H - 1);
    g_mc_short_row_threshold = clamp_i16(g_mc_short_row_threshold, 0, MC_IMAGE_H - 1);
    if(g_mc_short_row_threshold <= g_mc_curve_row_threshold)
        g_mc_short_row_threshold = g_mc_curve_row_threshold + 1;
    g_curve_row_threshold = g_mc_curve_row_threshold;
    g_short_row_threshold = g_mc_short_row_threshold;

    g_mc_gyro_kd = clamp_i16(g_mc_gyro_kd, 0, 30);
    g_gyro_kd = g_mc_gyro_kd;

    g_mc_inner_min_speed = clamp_i16(g_mc_inner_min_speed, -6000, MC_MOTOR_LIMIT);
    g_inner_min_speed = g_mc_inner_min_speed;

    // 起步加速：速度限幅，持续时间 0~5 秒换算为 5ms 滴答
    g_mc_launch_speed = clamp_i16(g_mc_launch_speed, -6000, MC_MOTOR_LIMIT);
    g_launch_speed = g_mc_launch_speed;
    if (g_mc_launch_seconds < 0.0f) g_mc_launch_seconds = 0.0f;
    if (g_mc_launch_seconds > 5.0f) g_mc_launch_seconds = 5.0f;
    g_launch_ticks_total = (int16)(g_mc_launch_seconds * 200.0f);

    // S弯可用窗口：start/end 0~25 秒（start=0且end=0 → 关闭S弯识别）
    if (g_mc_no_s_start < 0.0f) g_mc_no_s_start = 0.0f;
    if (g_mc_no_s_start > 25.0f) g_mc_no_s_start = 25.0f;
    if (g_mc_no_s_end < 0.0f) g_mc_no_s_end = 0.0f;
    if (g_mc_no_s_end > 25.0f) g_mc_no_s_end = 25.0f;

    // 强制弯道区间：start/end 0~25 秒（0,0 → 关闭）
    if (g_mc_force_curve_start < 0.0f) g_mc_force_curve_start = 0.0f;
    if (g_mc_force_curve_start > 25.0f) g_mc_force_curve_start = 25.0f;
    if (g_mc_force_curve_end < 0.0f) g_mc_force_curve_end = 0.0f;
    if (g_mc_force_curve_end > 25.0f) g_mc_force_curve_end = 25.0f;

    // Kp/Kd范围0~500，Alpha范围0~1，MaxOut范围0~10000。
    if (g_straight_pd.fKp < 0.0f) g_straight_pd.fKp = 0.0f;
    if (g_straight_pd.fKp > 500.0f) g_straight_pd.fKp = 500.0f;
    if (g_straight_pd.fKd < 0.0f) g_straight_pd.fKd = 0.0f;
    if (g_straight_pd.fKd > 500.0f) g_straight_pd.fKd = 500.0f;
    if (g_straight_pd.alpha < 0.0f) g_straight_pd.alpha = 0.0f;
    if (g_straight_pd.alpha > 1.0f) g_straight_pd.alpha = 1.0f;
    if (g_straight_pd.fMax_Out < 0.0f) g_straight_pd.fMax_Out = 0.0f;
    if (g_straight_pd.fMax_Out > 10000.0f) g_straight_pd.fMax_Out = 10000.0f;

    if (g_long_pd.fKp < 0.0f) g_long_pd.fKp = 0.0f;
    if (g_long_pd.fKp > 500.0f) g_long_pd.fKp = 500.0f;
    if (g_long_pd.fKd < 0.0f) g_long_pd.fKd = 0.0f;
    if (g_long_pd.fKd > 500.0f) g_long_pd.fKd = 500.0f;
    if (g_long_pd.alpha < 0.0f) g_long_pd.alpha = 0.0f;
    if (g_long_pd.alpha > 1.0f) g_long_pd.alpha = 1.0f;
    if (g_long_pd.fMax_Out < 0.0f) g_long_pd.fMax_Out = 0.0f;
    if (g_long_pd.fMax_Out > 10000.0f) g_long_pd.fMax_Out = 10000.0f;

    if (g_short_pd.fKp < 0.0f) g_short_pd.fKp = 0.0f;
    if (g_short_pd.fKp > 500.0f) g_short_pd.fKp = 500.0f;
    if (g_short_pd.fKd < 0.0f) g_short_pd.fKd = 0.0f;
    if (g_short_pd.fKd > 500.0f) g_short_pd.fKd = 500.0f;
    if (g_short_pd.alpha < 0.0f) g_short_pd.alpha = 0.0f;
    if (g_short_pd.alpha > 1.0f) g_short_pd.alpha = 1.0f;
    if (g_short_pd.fMax_Out < 0.0f) g_short_pd.fMax_Out = 0.0f;
    if (g_short_pd.fMax_Out > 10000.0f) g_short_pd.fMax_Out = 10000.0f;

    if (g_curve_pd.fKp < 0.0f) g_curve_pd.fKp = 0.0f;
    if (g_curve_pd.fKp > 500.0f) g_curve_pd.fKp = 500.0f;
    if (g_curve_pd.fKd < 0.0f) g_curve_pd.fKd = 0.0f;
    if (g_curve_pd.fKd > 500.0f) g_curve_pd.fKd = 500.0f;
    if (g_curve_pd.alpha < 0.0f) g_curve_pd.alpha = 0.0f;
    if (g_curve_pd.alpha > 1.0f) g_curve_pd.alpha = 1.0f;
    if (g_curve_pd.fMax_Out < 0.0f) g_curve_pd.fMax_Out = 0.0f;
    if (g_curve_pd.fMax_Out > 10000.0f) g_curve_pd.fMax_Out = 10000.0f;

    if (g_brake_pd.fKp < 0.0f) g_brake_pd.fKp = 0.0f;
    if (g_brake_pd.fKp > 500.0f) g_brake_pd.fKp = 500.0f;
    if (g_brake_pd.fKd < 0.0f) g_brake_pd.fKd = 0.0f;
    if (g_brake_pd.fKd > 500.0f) g_brake_pd.fKd = 500.0f;
    if (g_brake_pd.alpha < 0.0f) g_brake_pd.alpha = 0.0f;
    if (g_brake_pd.alpha > 1.0f) g_brake_pd.alpha = 1.0f;
    if (g_brake_pd.fMax_Out < 0.0f) g_brake_pd.fMax_Out = 0.0f;
    if (g_brake_pd.fMax_Out > 10000.0f) g_brake_pd.fMax_Out = 10000.0f;

    if (g_s_curve_pd.fKp < 0.0f) g_s_curve_pd.fKp = 0.0f;
    if (g_s_curve_pd.fKp > 500.0f) g_s_curve_pd.fKp = 500.0f;
    if (g_s_curve_pd.fKd < 0.0f) g_s_curve_pd.fKd = 0.0f;
    if (g_s_curve_pd.fKd > 500.0f) g_s_curve_pd.fKd = 500.0f;
    if (g_s_curve_pd.alpha < 0.0f) g_s_curve_pd.alpha = 0.0f;
    if (g_s_curve_pd.alpha > 1.0f) g_s_curve_pd.alpha = 1.0f;
    if (g_s_curve_pd.fMax_Out < 0.0f) g_s_curve_pd.fMax_Out = 0.0f;
    if (g_s_curve_pd.fMax_Out > 10000.0f) g_s_curve_pd.fMax_Out = 10000.0f;

    General_PD_Update(&g_straight_pd,
                      g_straight_pd.fKp, g_straight_pd.fKd,
                      g_straight_pd.alpha, g_straight_pd.fMax_Out);
    General_PD_Update(&g_long_pd,
                      g_long_pd.fKp, g_long_pd.fKd,
                      g_long_pd.alpha, g_long_pd.fMax_Out);
    General_PD_Update(&g_short_pd,
                      g_short_pd.fKp, g_short_pd.fKd,
                      g_short_pd.alpha, g_short_pd.fMax_Out);
    General_PD_Update(&g_curve_pd,
                      g_curve_pd.fKp, g_curve_pd.fKd,
                      g_curve_pd.alpha, g_curve_pd.fMax_Out);
    General_PD_Update(&g_brake_pd,
                      g_brake_pd.fKp, g_brake_pd.fKd,
                      g_brake_pd.alpha, g_brake_pd.fMax_Out);
    General_PD_Update(&g_s_curve_pd,
                      g_s_curve_pd.fKp, g_s_curve_pd.fKd,
                      g_s_curve_pd.alpha, g_s_curve_pd.fMax_Out);
}
