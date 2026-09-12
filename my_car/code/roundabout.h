/*
 * roundabout.h
 *
 *  Created on: 2026-09-10
 *      Author: LiuRuiKai / Antigravity
 *
 *  三轮智能车环岛识别与补线模块
 *  移植自上位机 mycar_algorithm.py 与 docs/环岛算法详解.md
 *  采用 1D 原地补线，零大数组，极低 RAM 开销 (<30 字节)
 */

#ifndef CODE_ROUNDABOUT_H_
#define CODE_ROUNDABOUT_H_

#include "zf_common_headfile.h"

// ─────────── 环岛侧向定义（小车视角）───────────
#define ROUNDABOUT_SIDE_NONE   0
#define ROUNDABOUT_SIDE_LEFT   1   // 左环岛（环岛在小车左边，数组大列号侧，兜底 w-1）
#define ROUNDABOUT_SIDE_RIGHT  2   // 右环岛（环岛在小车右边，数组小列号侧，兜底 0）

// ─────────── 环岛状态机（0~8）───────────
#define ROUNDABOUT_STATE_NONE  0   // 未激活/常态
#define ROUNDABOUT_STATE_1     1   // 状态1：下+中+上三拐点齐全，入口分段补线
#define ROUNDABOUT_STATE_2     2   // 状态2：中+上两拐点，向底部拉线
#define ROUNDABOUT_STATE_3     3   // 状态3：拉线入环（对侧单侧拉线）
#define ROUNDABOUT_STATE_4     4   // 状态4：环岛内转弯（锁死）
#define ROUNDABOUT_STATE_5     5   // 状态5：拉线出环
#define ROUNDABOUT_STATE_6     6   // 状态6：直道摆正（拉线）
#define ROUNDABOUT_STATE_7     7   // 状态7：拉线直行
#define ROUNDABOUT_STATE_8     8   // 状态8：退出并复位

// ─────────── 算法参数阈值（与上位机保持完全一致）───────────
#define ROUNDABOUT_LOST_TH            18   // 前置门票：环岛侧丢线行数阈值（≥18行）
#define ROUNDABOUT_BOTTOM_LOST_TH     15   // 状态1 vs 2：底部25行丢线阈值（≤15进状态1，>15进状态2）
#define ROUNDABOUT_JUMP_TH            3    // 拐点跳变列数阈值（>3列）
#define ROUNDABOUT_STABLE_TH          4    // 拐点后连续2行稳定列变化阈值（<4列）
#define ROUNDABOUT_MID_COL_DIST       40   // 中拐点与上拐点列距阈值（≤40列）
#define ROUNDABOUT_MID_OUTWARD_ROWS   3    // 中/出环拐点同向向外累积行数
#define ROUNDABOUT_EXIT_SLOPE_COEFF   2.0f // 出环补线斜率放大系数

// ─────────── 状态3切入行阈值（支持 OLED 与按键实时调节）───────────
extern int16 g_roundabout_state3_min_y; // 状态3(拉线入环)进入条件：上拐点行号下限（默认47）
extern int16 g_roundabout_state3_max_y; // 状态3(拉线入环)进入条件：上拐点行号上限（默认57）

/** 初始化环岛模块状态 */
void Roundabout_Init(void);

/** 强制重置环岛模块到状态0 */
void Roundabout_Reset(void);

/**
 * 环岛识别与补线主入口
 * 执行在十字检测之前。
 * 就地读取并修改 car_left / car_right / car_center。
 * 返回 1 表示本帧进行了环岛补线，0 表示未补线。
 */
uint8 Roundabout_Process(
    const uint8 *image,
    uint16 width,
    uint16 height,
    uint8 thresh,
    int16 *car_left,
    int16 *car_right,
    int16 *car_center,
    const uint8 *left_ok,
    const uint8 *right_ok,
    int16 left_max_count,
    int16 right_max_count,
    int16 left_max_col,
    int16 right_max_col);

/** 环岛是否处于激活状态（状态 1~7） */
uint8 Roundabout_IsActive(void);

/** 获取当前环岛状态（0~8） */
uint8 Roundabout_GetState(void);

/** 获取当前环岛侧向（0=无，1=左，2=右） */
uint8 Roundabout_GetSide(void);

/** 拐点坐标查询接口（供显示/调试） */
int16 Roundabout_GetCornerDownY(void);
int16 Roundabout_GetCornerMidY(void);
int16 Roundabout_GetCornerUpY(void);
int16 Roundabout_GetExitCornerY(void);

#endif /* CODE_ROUNDABOUT_H_ */
