/*
 * Motion Control.h
 *
 * 三轮智能车运动控制模块 —— 精简公开接口
 *
 * 外部模块只负责：
 *   1. 初始化；
 *   2. 在主循环处理摄像头新帧；
 *   3. 在 10ms 中断执行轻量控制；
 *   4. 切换工作模式或读取统一状态。
 *
 * 图像算法、摄像头转向 PD、IMU 采集和双轮速度闭环均由 Motion Control.c 内部组织。
 */

#ifndef MOTION_CONTROL_H_
#define MOTION_CONTROL_H_

#include "zf_common_headfile.h"

#define MC_IMAGE_W           (MT9V03X_W)
#define MC_IMAGE_H           (MT9V03X_H)

// ─────────── 人工调节参数（修改后需重新编译） ───────────
#define MC_MOTOR_LIMIT       (8000)  // 电机正反转上限（对称 ±值，10000=100%占空比）
#define MC_OUT_TRACK_ROWS     (3)     // 出线检测使用的近车行数
#define MC_ROAD_MIN_FIT_POINTS (5)    // 最小二乘拟合至少需要5个中线点

// 工作模式统一由 MotionControl_SetMode() 切换。
typedef enum
{
    MC_MODE_IDLE = 0,        // 待机，电机停止
    MC_MODE_AUTO_RUN,        // 正常巡线并驱动电机
    MC_MODE_CAMERA_PREVIEW,  // 只处理/显示摄像头，电机停止
    MC_MODE_MOTOR_TEST,      // 电机测试：编码器闭环速度控制
    MC_MODE_MONITOR          // Data 页：计算控制量但不驱动电机
} MotionControlMode;

typedef enum
{
    MC_ROAD_SHORT_STRAIGHT = 0,  // 短直道：直道判定 + 连续直道帧数 < 35
    MC_ROAD_LONG_STRAIGHT,       // 长直道：直道判定 + 连续直道帧数 ≥ 35
    MC_ROAD_SMALL_BRAKE,         // 小减速：减速区 + 前驱非长直道
    MC_ROAD_BIG_BRAKE,           // 大减速：减速区 + 前驱长直道
    MC_ROAD_CURVE,               // 弯道：交点行 ≤ 弯道阈值
    MC_ROAD_S_CURVE,             // S弯道：中线趋势反转点≥2（使用S弯道独立PD/速度，默认复用弯道）
    MC_ROAD_ROUNDABOUT           // 环岛：环岛状态机激活（状态1~7）
} MotionRoadType;

// OLED 和调试模块一次取得完整状态，避免大量零散 Getter。
typedef struct
{
    MotionControlMode mode;
    const uint8 *processed_image;

    int16 deviation;
    float roll;
    float pitch;
    float yaw;
    float gyro_z;
    float pd_output;
    float gyro_output;
    float lock_row;               // 当前锁定侧交点行号，-1 表示无交点
    MotionRoadType road_type;

    int16 motor_left;
    int16 motor_right;
    int16 encoder_left_speed;
    int16 encoder_right_speed;
    int16 encoder_avg_speed;      // 实际车速（两轮平均 (L+R)/2）
    int16 target_speed;           // 统一目标速度
    int16 target_speed_left;      // 目标速度（左，兼容）
    int16 target_speed_right;     // 目标速度（右，兼容）
    float speed_pi_out;           // 统一速度环 PI 计算输出
    float speed_i_out;            // 统一速度环积分累加项
    float speed_pi_left;          // 速度环 PI 计算输出（左，兼容）
    float speed_pi_right;         // 速度环 PI 计算输出（右，兼容）
    float speed_i_left;           // 速度环积分累加项（左，兼容）
    float speed_i_right;          // 速度环积分累加项（右，兼容）
    uint8 otsu_threshold;
    uint8 otsu_raw;               // 大津法原始计算结果（限幅前）
    uint8 line_valid;
    uint8 near_avg;
    uint8 auto_run_locked;
    uint8 cross_active;         // 十字补线激活标志
    uint8 diag_state;           // 斜入状态：0无 1左有效 2右有效 3左无效 4右无效
    uint8 roundabout_state;     // 环岛状态：0~8
    uint8 roundabout_side;      // 环岛侧向：0无 1左 2右
} MotionControlStatus;

// Scene_optimization_algorithm 当前仍直接使用以下边界结果。
extern int16 g_left_edge[];
extern int16 g_right_edge[];
extern int16 g_center_line[];
extern uint8 g_boundary_left[];
extern uint8 g_boundary_right[];
extern int16 g_left_max_white_count;
extern int16 g_right_max_white_count;

/** 初始化电机、摄像头、IMU 和内部运行状态。main() 中调用一次。 */
void MotionControl_Init(void);

/** 主循环调用：检测并处理一帧摄像头图像。 */
void MotionControl_ProcessFrame(void);

/** TIM2 以 5ms 周期调用：执行 IMU 读取、失效保护和电机控制。 */
void MotionControl_ControlTick(void);

/** 立即停车并退出当前运行模式。 */
void MotionControl_Stop(void);

/** 统一切换待机、巡线、摄像头、电机测试和静默监视模式。 */
void MotionControl_SetMode(MotionControlMode mode);

/** 仅在 MC_MODE_MOTOR_TEST 下有效；参数为目标速度（5ms编码器计数差，与巡航同单位）。 */
void MotionControl_SetMotorTest(int16 left_speed, int16 right_speed);

/** 一次读取完整运行状态。 */
void MotionControl_GetStatus(MotionControlStatus *status);

/** 将 config.c 中的参数限幅并应用到运动控制。 */
void MotionControl_ApplyParams(void);

#endif /* MOTION_CONTROL_H_ */
