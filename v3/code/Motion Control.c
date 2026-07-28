/*
 * Motion Control.c
 *
 * 三轮智能车运动控制模块
 *
 * 核心架构：统一模式切换 + 外部算法模块 + 摄像头 PD 差速 + IMU 仅采集显示。
 *
 * 关键规范：
 *   1. 运动控制模式（MotionControlMode）统一由外部调用 SetMode 切换。
 *      模块内部根据当前模式决定处理哪些环节、是否下发电机。
 *
 *   2. 图像处理（3×3 滤波、大津法、最长白列搜线）已提取到
 *      General_algorithm.c，Motion Control.c 只负责调用和编排。
 *
 *   3. 转向为纯摄像头 PD，IMU 角速度仅记录与显示，不参与控制。
 */

#include "Motion Control.h"
#include "config.h"
#include "General_algorithm.h"
#include "motor.h"
#include "Scene_optimization_algorithm.h"

// ─────────── 模块内部运行参数 ───────────
// 这些参数在 config.c / config.h 中有同名全局变量（加 g_mc_ 前缀）。
// 上电时从 Flash 加载 → ApplyParams() 同步到此处。
static int16   g_cruise_speed = 2500;   // 基准巡航速度（10000=100%占空比）
static int16   g_aim_row      = 35;    // 偏差计算行号（OLED 显示 1~70，下标 0~69）
static uint8   g_track_threshold = 170;// 出线检测灰度平均值阈值
static int16   g_steer_deadzone = 5;   // 转向死区（偏差绝对值 < 此值不转）
static float   g_outer_gain    = 0.8f; // 外轮增益（不对称差速，OLED可调，默认0.8）
static float   g_inner_gain    = 1.3f; // 内轮增益（不对称差速，OLED可调，默认1.3）
static float   g_dev_lpf_alpha = 0.4f; // 偏差低通滤波系数（新数据权重）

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

// IMU 数据（仅采集与显示，不参与控制）
static float g_roll, g_pitch, g_yaw;
static float g_gyro_z;                 // 滤波后的 Z 轴角速度

// 电机输出缓存
static int16 g_motor_left;
static int16 g_motor_right;
static int16 g_outer_wheel;            // 当前外轮：0=直行/停止, 1=左轮, 2=右轮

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

// ─────────── 图像处理流水线 ───────────
/*
 * mc_image_process()
 *
 * 输入：mt9v03x_image（摄像头原始帧，70×188）
 * 输出：g_deviation（滤波后偏差）、g_camera_pd.fCtrl_Out（PD 输出）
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

    // 4) 十字补线（暂关闭，保留 Scene 模块备用）
    // Scene_FindCrossTurnPoint();
    // Scene_CrossLineRepair();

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
        General_PD_Clear(&g_camera_pd);
        return;
    }

    // 6) 计算偏差（单行）：图像中列(94) - 目标行中线X
    int16 dev_row = g_aim_row - 1;
    if (dev_row < 0) dev_row = 0;
    if (dev_row < MC_IMAGE_H)
        g_raw_deviation = (int16)(MC_IMAGE_W / 2 - g_center_line[dev_row]);

    // 7) 偏差低通滤波（OLED 可调 DevAlpha）
    g_deviation = (int16)(g_deviation * (1.0f - g_dev_lpf_alpha)
                        + g_raw_deviation * g_dev_lpf_alpha);

    // 8) 死区处理 + PD 计算（只算一次，不放在 ControlTick 重复计算 D 项）
    {
        int16 pd_error = g_deviation;
        int16 abs_dev = pd_error;
        if (abs_dev < 0) abs_dev = -abs_dev;
        if (abs_dev < g_steer_deadzone) pd_error = 0;
        General_PD_Calculate(&g_camera_pd, (float)pd_error);
    }
}

// ─────────── IMU 采集 ───────────
/*
 * mc_imu_read()
 *
 * 读取 IMU660RA 数据并更新姿态角与滤波后的 Z 轴角速度。
 * 当前 IMU 仅用于 Data 页显示，不参与任何控制决策。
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

    // 一阶低通滤波
    g_gyro_z = MC_GYRO_LPF_ALPHA * imu660_data.gyro_z
             + (1.0f - MC_GYRO_LPF_ALPHA) * g_gyro_z;
}

// ─────────── 转向执行 ───────────
/*
 * mc_steering_control()
 *
 * 从 g_camera_pd.fCtrl_Out 获取 PD 输出，计算差速并限幅。
 *
 *    L = cruise + PD_output
 *    R = cruise - PD_output
 *
 *  偏差>0 → PD>0 → L 快 R 慢（可反转）→ 右转修正。
 *  IMU 不参与控制量计算。
 *
 *  仅在 MC_MODE_AUTO_RUN 下实际驱动电机。
 */
static void mc_steering_control(void) {
    int16 base_speed = g_cruise_speed;
    float steer = g_camera_pd.fCtrl_Out;
    int16 left, right;

    // ── 丢线保护：停车 + 锁定，必须重新进入 Auto Run 才能再次启动 ──
    if (!g_line_valid) {
        g_auto_run_locked = 1;                 // 锁住巡线
        g_mode = MC_MODE_IDLE;                 // 回到待机
        g_motor_left = g_motor_right = 0;      // 清电机缓存
        General_PD_Clear(&g_camera_pd);        // 清 PD 历史（重新入线时不带旧 D 项）
        motor_stop_all();                       // 物理停电机
        return;
    }

    // ── 限幅基准速度 ──
    base_speed = clamp_i16(base_speed, 0, MC_MOTOR_LIMIT);

    // ── 不对称差速：外轮增益小、内轮增益大，缩小转弯半径 ──
    //  steer>0(右转) → L=外轮(outer_gain), R=内轮(inner_gain)
    //  steer<0(左转) → R=外轮(outer_gain), L=内轮(inner_gain)
    if (steer > 0.0f) {                                                // 右转
        left  = (int16)((float)base_speed + steer * g_outer_gain);     // 左轮外轮
        right = (int16)((float)base_speed - steer * g_inner_gain);     // 右轮内轮
        g_outer_wheel = 1;                                             // 左轮为外轮
    } else if (steer < 0.0f) {                                         // 左转
        left  = (int16)((float)base_speed + steer * g_inner_gain);     // 左轮内轮
        right = (int16)((float)base_speed - steer * g_outer_gain);     // 右轮外轮
        g_outer_wheel = 2;                                             // 右轮为外轮
    } else {                                                           // 直行
        left  = base_speed;
        right = base_speed;
        g_outer_wheel = 0;
    }

    // ── 等比限幅 ──
    //  当左右电机任一峰值 > MC_MOTOR_LIMIT 时，等比例压缩两者。
    //  保留正负号，因此急弯时内侧电机可以反转。
    int16 peak = left > 0 ? left : -left;      // 取左轮绝对值
    if (right > peak) peak = right;            // 取右轮正峰值
    if (-right > peak) peak = -right;          // 取右轮负峰值
    if (peak > MC_MOTOR_LIMIT) {               // 峰值越限→等比压缩
        left  = (int16)((int32)left  * MC_MOTOR_LIMIT / peak);
        right = (int16)((int32)right * MC_MOTOR_LIMIT / peak);
    }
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
 * 将内部状态清零、PD 参数同步到 General_PD 引擎。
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
    g_motor_left = g_motor_right = 0;          // 电机输出缓存
    g_outer_wheel = 0;                         // 外轮标记清零
    g_mode = MC_MODE_IDLE;                     // 默认待机模式
    g_auto_run_ticks_left = 0;                 // 超时倒计时清零
    g_auto_run_locked = 0;                     // 巡线锁定标志清零

    // ── PD 控制器初始化：同步 config.c 参数，清空历史误差 ──
    General_PD_Update(&g_camera_pd, g_camera_pd.fKp, g_camera_pd.fKd,
                      g_camera_pd.alpha, g_camera_pd.fMax_Out);
    General_PD_Clear(&g_camera_pd);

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
    // ── 仅 AUTO_RUN 和 MONITOR 模式下才进入控制计算 ──
    if (g_mode != MC_MODE_AUTO_RUN && g_mode != MC_MODE_MONITOR) return;

    // ── 超时倒计时：仅 AUTO_RUN 模式计时，MONITOR 不计 ──
    if (g_mode == MC_MODE_AUTO_RUN && g_auto_run_ticks_left > 0) {
        g_auto_run_ticks_left--;                           // 每滴答减 1
        if (g_auto_run_ticks_left == 0) {                  // 时间到
            g_auto_run_locked = 1;                         // 锁住巡线
            g_mode = MC_MODE_IDLE;                         // 回到待机
            g_motor_left = g_motor_right = 0;              // 清电机缓存
            General_PD_Clear(&g_camera_pd);                // 清 PD 历史
            motor_stop_all();                               // 物理停电机
            return;
        }
    }

    // ── 读取 IMU（仅显示，不参与控制） ──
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
    g_outer_wheel = 0;
    General_PD_Clear(&g_camera_pd);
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
 * 在切换到目标模式前先停电机、清 PD 历史、清超时，
 * 防止上一模式的残留状态影响新模式。
 *
 * 切换到 MC_MODE_AUTO_RUN 时自动重置超时倒计时。
 * 切换到 MC_MODE_MONITOR 时不启动定时器（静默监视）。
 */
void MotionControl_SetMode(MotionControlMode mode) {
    if (mode < MC_MODE_IDLE || mode > MC_MODE_MONITOR)
        mode = MC_MODE_IDLE;

    // 切换前停电机 + 清 PD 历史，避免状态残留
    g_motor_left = g_motor_right = 0;
    motor_stop_all();
    General_PD_Clear(&g_camera_pd);
    g_auto_run_ticks_left = 0;

    if (mode == MC_MODE_AUTO_RUN)
        g_auto_run_ticks_left = g_auto_run_timeout * 200;  // 5ms 滴答，秒→滴答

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
    status->pd_output        = g_camera_pd.fCtrl_Out;
    status->motor_left       = g_motor_left;
    status->motor_right      = g_motor_right;
    status->otsu_threshold   = g_otsu_threshold;
    status->line_valid       = g_line_valid;
    status->near_avg         = g_near_avg;
    status->auto_run_locked  = g_auto_run_locked;
    status->outer_wheel      = g_outer_wheel;
}

/**
 * 同步 config.c 中的全局参数到模块内部
 * 在 mc_param_load_from_flash() 后调用，所有参数限幅后生效。
 * 覆盖 Cruise、偏差行、TrackTH、死区、超时、PD 参数。
 */
void MotionControl_ApplyParams(void) {
    float kp     = g_camera_pd.fKp;
    float kd     = g_camera_pd.fKd;
    float alpha  = g_camera_pd.alpha;
    float max_out = g_camera_pd.fMax_Out;

    g_mc_cruise_speed = clamp_i16(g_mc_cruise_speed, 0, MC_MOTOR_LIMIT);
    g_cruise_speed = g_mc_cruise_speed;

    g_mc_aim_row = clamp_i16(g_mc_aim_row, 1, MC_IMAGE_H);
    g_aim_row = g_mc_aim_row;

    g_track_threshold = g_mc_track_threshold;

    g_mc_steer_deadzone = clamp_i16(g_mc_steer_deadzone, 0, 20);
    g_steer_deadzone = g_mc_steer_deadzone;

    g_mc_auto_run_timeout = clamp_i16(g_mc_auto_run_timeout, 1, 120);
    g_auto_run_timeout = g_mc_auto_run_timeout;

    // 不对称差速参数：限幅后同步
    if (g_mc_outer_gain < 0.1f) g_mc_outer_gain = 0.1f;
    if (g_mc_outer_gain > 3.0f) g_mc_outer_gain = 3.0f;
    g_outer_gain = g_mc_outer_gain;

    if (g_mc_inner_gain < 0.1f) g_mc_inner_gain = 0.1f;
    if (g_mc_inner_gain > 3.0f) g_mc_inner_gain = 3.0f;
    g_inner_gain = g_mc_inner_gain;

    if (g_mc_dev_lpf_alpha < 0.0f) g_mc_dev_lpf_alpha = 0.0f;
    if (g_mc_dev_lpf_alpha > 1.0f) g_mc_dev_lpf_alpha = 1.0f;
    g_dev_lpf_alpha = g_mc_dev_lpf_alpha;

    if (kp < 0.0f) kp = 0.0f;
    if (kp > 1000.0f) kp = 1000.0f;
    if (kd < 0.0f) kd = 0.0f;
    if (kd > 1000.0f) kd = 1000.0f;
    if (alpha < 0.0f) alpha = 0.0f;
    if (alpha > 1.0f) alpha = 1.0f;
    if (max_out < 0.0f) max_out = 0.0f;
    if (max_out > (float)MC_MOTOR_LIMIT) max_out = (float)MC_MOTOR_LIMIT;

    General_PD_Update(&g_camera_pd, kp, kd, alpha, max_out);
}
