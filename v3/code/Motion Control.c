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
 *   2. 图像处理（3×3 滤波、大津法、最长白列搜线）已提取到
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

// ─────────── 模块内部运行参数 ───────────
// 这些参数在 config.c / config.h 中有同名全局变量（加 g_mc_ 前缀）。
// 上电时从 Flash 加载 → ApplyParams() 同步到此处。
static int16   g_straight_cruise_speed = 3000; // 直道巡航速度
static int16   g_short_cruise_speed = 3000;    // 短直道巡航速度
static int16   g_curve_cruise_speed = 1500;    // 弯道巡航速度
static int16   g_aim_row      = 35;    // 偏差计算行号（OLED 显示 1~70，下标 0~69）
static uint8   g_track_threshold = 170;// 出线检测灰度平均值阈值
static int16   g_steer_deadzone = 5;   // 转向死区（偏差绝对值 < 此值不转）
static float   g_dev_lpf_alpha = 0.4f; // 偏差低通滤波系数（新数据权重）
static float   g_short_threshold = 0.15f;// |Slope| < 此为纯直道
static float   g_curve_threshold = 0.55f; // |Slope| ≥ 此为弯道
static int16   g_gyro_kd = 3;            // Z轴角速度阻尼系数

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
static MotionRoadType g_road_type = MC_ROAD_STRAIGHT;
static MotionRoadType g_road_candidate = MC_ROAD_STRAIGHT;
static uint8 g_road_candidate_frames;
static float g_road_slope;
static float g_pd_output;

// 电机输出缓存
static int16 g_motor_left;
static int16 g_motor_right;

// 工作模式+超时（由 SetMode 管理）
static volatile MotionControlMode g_mode = MC_MODE_IDLE;
static int16   g_auto_run_timeout = 7;     // 超时秒数（OLED 可调）
static int16   g_auto_run_ticks_left = 0;  // 剩余滴答数（10ms/滴答）
static volatile uint8 g_auto_run_locked;   // 1=超时或出线锁定，需退出重进

// 共享图像缓存（188×70，避免栈溢出）
static uint8 g_processed_image[MC_IMAGE_H][MC_IMAGE_W];
static uint8 g_otsu_threshold = 128;

// ─────────── 工具函数 ───────────
static int16 clamp_i16(int16 v, int16 lo, int16 hi) {
    return v < lo ? lo : v > hi ? hi : v;
}

static float abs_float(float value) {
    return value < 0.0f ? -value : value;
}

static tag_PD_T *mc_active_pd(void) {
    if (g_road_type == MC_ROAD_CURVE) return &g_curve_pd;
    if (g_road_type == MC_ROAD_SHORT_STRAIGHT) return &g_short_pd;
    return &g_straight_pd;
}

static void mc_clear_all_pd(void) {
    General_PD_Clear(&g_straight_pd);
    General_PD_Clear(&g_short_pd);
    General_PD_Clear(&g_curve_pd);
    g_pd_output = 0.0f;
}

/*
 * 立即切换道路类型。十字补线成功时调用本函数强制进入直道，
 * 不等待普通道路识别的连续3帧确认。
 */
static void mc_force_road_type(MotionRoadType road_type) {
    if (road_type != g_road_type) {
        g_road_type = road_type;
        General_PD_Clear(mc_active_pd()); // 新控制器不继承旧道路的D项历史
        g_pd_output = 0.0f;
    }
    g_road_candidate = g_road_type;
    g_road_candidate_frames = 0;
}

/*
 * 普通帧道路状态确认：连续 MC_ROAD_CONFIRM_FRAMES 帧都指向新状态才切换。
 */
static void mc_update_road_type(MotionRoadType road_type) {
    if (road_type == g_road_type) {
        g_road_candidate = g_road_type;
        g_road_candidate_frames = 0;
        return;
    }

    if (road_type != g_road_candidate) {
        g_road_candidate = road_type;
        g_road_candidate_frames = 1;
    } else if (g_road_candidate_frames < MC_ROAD_CONFIRM_FRAMES) {
        g_road_candidate_frames++;
    }

    if (g_road_candidate_frames >= MC_ROAD_CONFIRM_FRAMES)
        mc_force_road_type(road_type);
}

// 拟合点不足时保留当前道路与Slope，但中断“连续3帧”计数。
static void mc_cancel_road_candidate(void) {
    g_road_candidate = g_road_type;
    g_road_candidate_frames = 0;
}

// ─────────── 图像处理流水线 ───────────
/*
 * mc_image_process()
 *
 * 输入：mt9v03x_image（摄像头原始帧，70×188）
 * 输出：g_deviation、g_road_type、g_pd_output
 *
 * 流水线：3×3 均值滤波 → Otsu 大津阈值 → 最长白列搜线 → 出线判定
 *       → 偏差计算 → 偏差低通滤波 → 死区处理 → PD 计算
 *
 * 偏差符号约定：
 *   正数 = 车偏左（中线在屏幕右侧）
 *   负数 = 车偏右（中线在屏幕左侧）
 *   0    = 完美居中
 */
static void mc_image_process(void) {
    int16 row, col;
    int16 fit_count;
    float fit_slope = 0.0f;
    uint8 fit_valid = 0;
    uint8 cross_repaired;

    // 1) 3×3 均值滤波 — 去噪
    AverageFilter3x3(&mt9v03x_image[0][0],
                     &g_processed_image[0][0],
                     MC_IMAGE_W, MC_IMAGE_H);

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

    // 摄像头物理旋转180°，数组左右与小车实际左右相反：
    //   数组小列号侧(搜线的left) = 小车右侧
    //   数组大列号侧(搜线的right) = 小车左侧
    // 统一交换为小车视角：g_left_edge=小车左，g_right_edge=小车右。
    // 中线对称不受影响；边界标志、最长白列计数同步交换保持一致。
    {
        int16  tmp_edge, tmp_count;
        uint8  tmp_ok;
        int16  row_i;
        for (row_i = 0; row_i < MC_IMAGE_H; row_i++) {
            tmp_edge            = g_left_edge[row_i];
            g_left_edge[row_i]  = g_right_edge[row_i];
            g_right_edge[row_i] = tmp_edge;

            tmp_ok                    = g_boundary_left[row_i];
            g_boundary_left[row_i]    = g_boundary_right[row_i];
            g_boundary_right[row_i]   = tmp_ok;
        }
        tmp_count                = g_left_max_white_count;
        g_left_max_white_count   = g_right_max_white_count;
        g_right_max_white_count  = tmp_count;
    }

    // 4) 场景补线：十字补线优先；非十字帧才判断直弯并执行普通归线
    FindCrossTurnPoint();
    cross_repaired = CrossLineRepair();
    if (!cross_repaired) {
        // 只拟合到左右最长白列中较短的一侧顶部，使用归线前的真实中线。
        fit_count = g_left_max_white_count < g_right_max_white_count
                  ? g_left_max_white_count : g_right_max_white_count;
        if (fit_count > MC_IMAGE_H) fit_count = MC_IMAGE_H;
        if (fit_count >= MC_ROAD_MIN_FIT_POINTS)
            fit_valid = LeastSquaresFit(
                g_center_line, (uint8)fit_count, &fit_slope);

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

    // 6) 更新道路类型。十字直接按直道；普通帧用Slope连续3帧确认。
    //    |slope| < short_threshold   → 纯直道
    //    short_threshold ≤ |slope| < curve_threshold → 短直道
    //    |slope| ≥ curve_threshold   → 弯道
    g_cross_active = cross_repaired;
    if (cross_repaired) {
        mc_force_road_type(MC_ROAD_STRAIGHT);
    } else if (fit_valid) {
        float abs_slope = abs_float(fit_slope);
        g_road_slope = fit_slope;
        if (abs_slope < g_short_threshold)
            mc_update_road_type(MC_ROAD_STRAIGHT);
        else if (abs_slope < g_curve_threshold)
            mc_update_road_type(MC_ROAD_SHORT_STRAIGHT);
        else
            mc_update_road_type(MC_ROAD_CURVE);
    } else {
        mc_cancel_road_candidate();
    }

    // 7) 计算偏差（单行）：图像中列(94) - 目标行中线X
    int16 dev_row = g_aim_row - 1;
    if (dev_row < 0) dev_row = 0;
    if (dev_row < MC_IMAGE_H)
        g_raw_deviation = (int16)(MC_IMAGE_W / 2 - g_center_line[dev_row]);

    // 8) 偏差低通滤波（OLED 可调 DevAlpha）
    g_deviation = (int16)(g_deviation * (1.0f - g_dev_lpf_alpha)
                        + g_raw_deviation * g_dev_lpf_alpha);

    // 9) 使用当前道路对应的PD（只算一次，不在ControlTick重复计算D项）
    {
        int16 pd_error = g_deviation;
        int16 abs_dev = pd_error;
        if (abs_dev < 0) abs_dev = -abs_dev;
        if (abs_dev < g_steer_deadzone) pd_error = 0;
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

    // 一阶低通滤波：新值0.5 + 旧值0.5，避免噪声直接形成PWM抖动。
    g_gyro_z = MC_GYRO_LPF_ALPHA * imu660_data.gyro_z
             + (1.0f - MC_GYRO_LPF_ALPHA) * g_gyro_z;

    /*
     * 实测：向右转 gyro_z>0，向左转 gyro_z<0。
     * 负号保证向右转时左轮减速、右轮加速，修正方向与旋转相反。
     */
    g_gyro_output = -(float)g_gyro_kd * g_gyro_z;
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

    if (g_road_type == MC_ROAD_CURVE)
        base_speed = g_curve_cruise_speed;
    else if (g_road_type == MC_ROAD_SHORT_STRAIGHT)
        base_speed = g_short_cruise_speed;
    else
        base_speed = g_straight_cruise_speed;

    // ── 发车前等待1秒：IMU滤波稳定 + 摄像头热身，不驱动电机 ──
    if (g_prestart_ticks > 0) {
        g_prestart_ticks--;
        g_motor_left = g_motor_right = 0;
        return;
    }

    // ── 丢线保护：停车 + 锁定，必须重新进入 Auto Run 才能再次启动 ──
    if (!g_line_valid) {
        g_auto_run_locked = 1;                 // 锁住巡线
        g_mode = MC_MODE_IDLE;                 // 回到待机
        g_motor_left = g_motor_right = 0;      // 清电机缓存
        mc_clear_all_pd();                      // 清PD历史（重新入线不带旧D项）
        motor_stop_all();                       // 物理停电机
        return;
    }

    // ── 限幅基准速度 ──
    base_speed = clamp_i16(base_speed, 0, MC_MOTOR_LIMIT);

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
    // ── 最终限幅保护（防溢出） ──
    left  = clamp_i16(left,  -MC_MOTOR_LIMIT, MC_MOTOR_LIMIT);
    right = clamp_i16(right, -MC_MOTOR_LIMIT, MC_MOTOR_LIMIT);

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

    // ── 内部状态清零 ──
    g_deviation     = 0;                       // 滤波后偏差
    g_raw_deviation = 0;                       // 原始偏差
    g_line_valid    = 0;                       // 出线标志
    g_roll = g_pitch = g_yaw = 0.0f;           // 姿态角
    g_gyro_z = 0.0f;                           // 陀螺仪 Z 轴
    g_gyro_output = 0.0f;                      // 陀螺仪电机修正量
    g_road_slope = 0.0f;                       // 最近一次有效拟合斜率
    g_road_type = MC_ROAD_STRAIGHT;            // 启动默认直道
    g_road_candidate = MC_ROAD_STRAIGHT;
    g_road_candidate_frames = 0;
    g_pd_output = 0.0f;
    g_motor_left = g_motor_right = 0;          // 电机输出缓存
    g_mode = MC_MODE_IDLE;                     // 默认待机模式
    g_auto_run_ticks_left = 0;                 // 超时倒计时清零
    g_auto_run_locked = 0;                     // 巡线锁定标志清零

    // ── 两套PD控制器初始化：同步 config.c 参数，清空历史误差 ──
    General_PD_Update(&g_straight_pd,
                      g_straight_pd.fKp, g_straight_pd.fKd,
                      g_straight_pd.alpha, g_straight_pd.fMax_Out);
    General_PD_Update(&g_curve_pd,
                      g_curve_pd.fKp, g_curve_pd.fKd,
                      g_curve_pd.alpha, g_curve_pd.fMax_Out);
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
    // ── 仅 AUTO_RUN 和 MONITOR 模式下才进入控制计算 ──
    if (g_mode != MC_MODE_AUTO_RUN && g_mode != MC_MODE_MONITOR) return;

    // ── 超时倒计时：仅 AUTO_RUN 模式计时，MONITOR 不计 ──
    if (g_mode == MC_MODE_AUTO_RUN && g_auto_run_ticks_left > 0) {
        g_auto_run_ticks_left--;                           // 每滴答减 1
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
        // 每次重新进入自动巡线都从直道参数开始。
        g_road_type = MC_ROAD_STRAIGHT;
        g_road_candidate = MC_ROAD_STRAIGHT;
        g_road_candidate_frames = 0;
        g_prestart_ticks = 200;                         // 发车前等待1秒（200×5ms）
        g_auto_run_ticks_left = g_auto_run_timeout * 200;  // 5ms 滴答，秒→滴答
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
    status->slope            = g_road_slope;
    status->road_type        = g_road_type;
    status->motor_left       = g_motor_left;
    status->motor_right      = g_motor_right;
    status->otsu_threshold   = g_otsu_threshold;
    status->line_valid       = g_line_valid;
    status->near_avg         = g_near_avg;
    status->auto_run_locked  = g_auto_run_locked;
    status->cross_active     = g_cross_active;
}

/**
 * 同步 config.c 中的全局参数到模块内部
 * 在 mc_param_load_from_flash() 后调用，所有参数限幅后生效。
 * 覆盖直/弯Cruise、偏差行、TrackTH、死区、超时、双PD和陀螺仪参数。
 */
void MotionControl_ApplyParams(void) {
    g_mc_straight_cruise_speed = clamp_i16(
        g_mc_straight_cruise_speed, 0, MC_MOTOR_LIMIT);
    g_mc_curve_cruise_speed = clamp_i16(
        g_mc_curve_cruise_speed, 0, MC_MOTOR_LIMIT);
    g_mc_short_cruise_speed = clamp_i16(
        g_mc_short_cruise_speed, 0, MC_MOTOR_LIMIT);
    g_straight_cruise_speed = g_mc_straight_cruise_speed;
    g_short_cruise_speed = g_mc_short_cruise_speed;
    g_curve_cruise_speed = g_mc_curve_cruise_speed;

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

    if (g_mc_short_threshold < 0.0f) g_mc_short_threshold = 0.0f;
    if (g_mc_short_threshold > 5.0f) g_mc_short_threshold = 5.0f;
    g_short_threshold = g_mc_short_threshold;

    if (g_mc_curve_threshold < 0.0f) g_mc_curve_threshold = 0.0f;
    if (g_mc_curve_threshold > 5.0f) g_mc_curve_threshold = 5.0f;
    g_curve_threshold = g_mc_curve_threshold;

    g_mc_gyro_kd = clamp_i16(g_mc_gyro_kd, 0, 30);
    g_gyro_kd = g_mc_gyro_kd;

    // Kp/Kd范围0~500，Alpha范围0~1，MaxOut范围0~10000。
    if (g_straight_pd.fKp < 0.0f) g_straight_pd.fKp = 0.0f;
    if (g_straight_pd.fKp > 500.0f) g_straight_pd.fKp = 500.0f;
    if (g_straight_pd.fKd < 0.0f) g_straight_pd.fKd = 0.0f;
    if (g_straight_pd.fKd > 500.0f) g_straight_pd.fKd = 500.0f;
    if (g_straight_pd.alpha < 0.0f) g_straight_pd.alpha = 0.0f;
    if (g_straight_pd.alpha > 1.0f) g_straight_pd.alpha = 1.0f;
    if (g_straight_pd.fMax_Out < 0.0f) g_straight_pd.fMax_Out = 0.0f;
    if (g_straight_pd.fMax_Out > 10000.0f) g_straight_pd.fMax_Out = 10000.0f;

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

    General_PD_Update(&g_straight_pd,
                      g_straight_pd.fKp, g_straight_pd.fKd,
                      g_straight_pd.alpha, g_straight_pd.fMax_Out);
    General_PD_Update(&g_short_pd,
                      g_short_pd.fKp, g_short_pd.fKd,
                      g_short_pd.alpha, g_short_pd.fMax_Out);
    General_PD_Update(&g_curve_pd,
                      g_curve_pd.fKp, g_curve_pd.fKd,
                      g_curve_pd.alpha, g_curve_pd.fMax_Out);
}
