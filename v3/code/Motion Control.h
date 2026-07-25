/*
 * Motion Control.h
 *
 *  三轮智能车运动控制模块 —— 公开接口
 *
 *  本模块内部封装了：
 *    - MT9V03X 摄像头图像处理（分块 Otsu 二值化 + 均值滤波 + 邻域约束边沿扫描）
 *    - IMU660RA 传感器融合（互补滤波姿态解算）
 *    - 差速转向控制算法（车道偏差 P 控制 + 陀螺阻尼 + 坡道补偿 + 盲推）
 *    - 电机 PWM 执行
 *
 *  外部（main / ISR）仅调用以下接口，不得直接访问模块内部数据和函数。
 *
 *  Created on: 2026年7月14日
 *      Author: 27277
 */

#ifndef MOTION_CONTROL_H_
#define MOTION_CONTROL_H_

#include "zf_common_headfile.h"

// 图像尺寸宏（Scene 模块也需要）
#define MC_IMAGE_W           (MT9V03X_W)
#define MC_IMAGE_H           (MT9V03X_H)

// MC_IMAGE_H = MT9V03X_H = 70（硬件直出，无需软件裁剪）

// 公开给 Scene_optimization_algorithm 读取的数组
extern int16 g_left_edge[];
extern int16 g_right_edge[];
extern int16 g_center_line[];
extern uint8 g_boundary_left[];
extern uint8 g_boundary_right[];
extern int16 g_left_max_white_count;   // 左最长白列从图像底部连续向上的白点数
extern int16 g_right_max_white_count;  // 右最长白列从图像底部连续向上的白点数

/*===========================================================================
 * 公开接口
 *===========================================================================*/

/**
 * 模块初始化
 *  内部依次调用：
 *    - motor_init()        电机 PWM + 方向引脚
 *    - mt9v03x_init()      摄像头 DVP
 *    - imu660ra_init()     IMU SPI3
 *  调用时机：main() 中，在所有外设时钟配置完成后调用一次。
 */
void MotionControl_Init(void);

/**
 * 主更新函数（100Hz）
 *  单次调用完成完整控制周期：
 *    1. 读取 IMU 陀螺仪 / 加速度计数据，更新姿态融合
 *    2. 检测摄像头新帧标志，有帧则执行图像处理流水线
 *    3. 融合视觉偏差与 IMU 角速度，计算差速输出
 *    4. 驱动电机执行
 *  调用时机：TIM2_IRQHandler（10ms 周期）中调用。
 *  注意：本函数内部不阻塞，必须在定时器中断上下文中运行。
 */
void MotionControl_Update(void);

/**
 * Process one completed camera frame in thread/main-loop context.
 * Heavy Otsu, boundary tracking and path fitting must not run in a timer ISR.
 */
void MotionControl_ProcessFrame(void);

/**
 * Lightweight 100 Hz control tick: IMU update, failsafe and motor output.
 * Call only from TIM2_IRQHandler.
 */
void MotionControl_ControlTick(void);

/**
 * 紧急停止
 *  立即将两电机 PWM 置零。
 */
void MotionControl_Stop(void);

/** 电机测试模式：暂停巡线/转向输出，仅允许测试模块直接控制 PWM。 */
void MotionControl_EnterMotorTest(void);
void MotionControl_SetMotorTest(int16 left_speed, int16 right_speed);
void MotionControl_ExitMotorTest(void);

/** 转向方向测试模式：强制指定偏差值（如+10/-10），结合算法验证左右转方向。 */
void MotionControl_EnterSteerTest(void);
void MotionControl_SetSteerTestDev(int16 dev);
int16 MotionControl_GetTestDeviation(void);
void MotionControl_ExitSteerTest(void);

/** 图像预览模式：继续运行实际巡线图像处理，但停止所有电机输出。 */
void MotionControl_EnterCameraPreview(void);
void MotionControl_ExitCameraPreview(void);
const uint8 *MotionControl_GetProcessedImage(void);
uint8 MotionControl_GetOtsuThreshold(void);

/** 自动巡线模式：允许完整控制循环（图像 + 转向 + 电机）。退出后停止电机。 */
void MotionControl_EnterAutoRun(void);
void MotionControl_ExitAutoRun(void);
uint8 MotionControl_IsAutoRunLocked(void);
void MotionControl_ClearAutoRunLock(void);
void MotionControl_DisableMotorOutput(void);
void MotionControl_EnableMotorOutput(void);

/**
 * 获取当前车道偏差（像素单位，供 OLED 显示）
 *  正值 = 偏左，负值 = 偏右，0 = 居中。
 */
int16 MotionControl_GetDeviation(void);

/**
 * 获取 IMU 融合后的欧拉角（供 OLED 显示）
 *  roll  / pitch / yaw 单位：度
 */
void MotionControl_GetIMUAngles(float *roll, float *pitch, float *yaw);
float MotionControl_GetGyroZ(void);
int16 MotionControl_GetCurveDegree(void);
uint8 MotionControl_GetLineValid(void);
uint8 MotionControl_GetNearAvg(void);

/**
 * 获取当前左/右电机 PWM 输出值（供 OLED 显示）
 *  范围 -100 ~ 100。
 */
void MotionControl_GetMotorOutput(int16 *left, int16 *right);

/*===========================================================================
 * 实时调参接口（OLED 菜单通过此接口修改控制参数）
 *===========================================================================*/

void MotionControl_SetCruiseSpeed(int16 speed);
void MotionControl_SetKSteer(float k);
void MotionControl_SetCurveGain(float gain);
void MotionControl_SetOutTrackRows(int16 rows);
void MotionControl_SetTrackThreshold(uint8 thresh);
void MotionControl_SetSteerDeadZone(int16 dz);
void MotionControl_SetAutoRunTimeout(int16 sec);
void MotionControl_SetCurveSpeedCoef(float coef);

// 立即应用 config.c 中的全局变量到模块内部（Flash 加载后调用）
void MotionControl_ApplyParams(void);

#endif /* MOTION_CONTROL_H_ */
