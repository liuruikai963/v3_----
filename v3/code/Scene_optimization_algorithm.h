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

// ==================== 斜入十字（封装接口） ====================

/** 斜入判型结果：无 / 左斜入 / 右斜入 */
#define SC_DIAG_NONE   0
#define SC_DIAG_LEFT   1
#define SC_DIAG_RIGHT  2

/** 斜入判型（纯函数）：返回 0无/1左/2右；zone 输出 0近半场/1远半场 */
uint8 DiagonalCrossDetect(const int16 *left, const int16 *right,
                          const int16 *center,
                          const uint8 *left_found, const uint8 *right_found,
                          int16 height, int16 width, uint8 *zone);

/** 二次扫线：就地交换错位边界并返回新上拐点行；未找到返回 -1 */
int16 DiagonalCrossFindUpperCorner(int16 *left, int16 *right, int16 *center,
                                   uint8 *left_found, uint8 *right_found,
                                   int16 height, int16 width, uint8 diag_type);

/** 边界尖点：mode 0=局部极大(右斜入右下) / 1=局部极小(左斜入左下)，允许平顶/平底 */
int16 DiagonalCrossFindSharpCorner(const int16 *edge, const uint8 *found,
                                   int16 end_row, uint8 mode);

/** 斜入有效性：返回 0=有效，非0=无效原因码
 *  1=未找到新上拐点  2=有效行不足  3=未找到下拐点  4=尖度不足  5=列差超限 */
uint8 DiagonalCrossValidate(const int16 *left, const int16 *right,
                            const int16 *center,
                            const uint8 *left_found, const uint8 *right_found,
                            const uint8 *raw_left_found, const uint8 *raw_right_found,
                            int16 height, int16 width,
                            uint8 diag_type, int16 upper_row,
                            int16 *invalid_code);

/** 斜入整帧处理：判型→保存原始→通用拐点→交换找新上拐点→有效性→合并。
 *  返回 1=本帧执行斜入补线，0=未执行（无效时恢复原始边界并回退普通十字）。
 *  内部按上位机顺序调用 FindCrossTurnPoint()（交换前检测通用拐点）。 */
uint8 DiagonalCrossRepair(void);

/** 斜入状态（供 SD 记录/调试）：0无 1左有效 2右有效 3左无效 4右无效 */
extern uint8 g_diag_state;
/** 斜入判型触发半场：0近半场 1远半场 */
extern uint8 g_diag_zone;

#endif // SCENE_OPTIMIZATION_ALGORITHM_H
