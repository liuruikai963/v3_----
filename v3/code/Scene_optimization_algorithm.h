/*
 * Scene_optimization_algorithm.h
 *
 * 场景优化算法模块
 *   - 十字路口拐点检测
 *   - 最小二乘拟合 + 补线
 *   - 非十字帧普通弯道归线
 */

#ifndef SCENE_OPTIMIZATION_ALGORITHM_H
#define SCENE_OPTIMIZATION_ALGORITHM_H

#include "config.h"

// ==================== 公开接口 ====================

/** 差分法检测左上拐点（远处，左边界向左突变，赛道变宽）
 *  @param down_y 已找到的下拐点 y，未找到时传 -1 跳过上下约束
 *  @return 拐点 y 坐标，未找到返回 -1 */
int16 FindLeftUpCorner(const int16 *left_edge,
                              const uint8 *boundary_left,
                              int16 valid_start, int16 height, int16 width,
                              int16 down_y);

/** 差分法检测右上拐点（远处，右边界向右突变，赛道变宽）
 *  @param down_y 已找到的下拐点 y，未找到时传 -1 跳过上下约束
 *  @return 拐点 y 坐标，未找到返回 -1 */
int16 FindRightUpCorner(const int16 *right_edge,
                               const uint8 *boundary_right,
                               int16 valid_start, int16 height, int16 width,
                               int16 down_y);

/** 从左上拐点向近处反向找左下拐点（范围 [0, up_row)）
 *  @param up_row 已找到的左上拐点 y
 *  @return 拐点 y 坐标，未找到返回 -1 */
int16 FindLeftDownCornerFromUp(const int16 *left_edge,
                                      const uint8 *boundary_left,
                                      int16 up_row, int16 height, int16 width);

/** 从右上拐点向近处反向找右下拐点（范围 [0, up_row)）
 *  @param up_row 已找到的右上拐点 y
 *  @return 拐点 y 坐标，未找到返回 -1 */
int16 FindRightDownCornerFromUp(const int16 *right_edge,
                                       const uint8 *boundary_right,
                                       int16 up_row, int16 height, int16 width);

/** 十字路口拐点检测（调用上面4个差分检测函数） */
void FindCrossTurnPoint(void);

/** 十字补线触发与最小二乘拟合：
 *  四拐点优先；仅有左右上拐点或只有一侧下拐点时按侧选择拟合方式。
 *  @return 1=本帧已执行十字补线，0=未执行 */
uint8 CrossLineRepair(void);

/** 非十字帧普通弯道归线：左右独立延伸截止边界并更新中线 */
void BoundaryReturnLineRepair(void);

#endif // SCENE_OPTIMIZATION_ALGORITHM_H
