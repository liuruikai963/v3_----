/*
 * Scene_optimization_algorithm.h
 *
 * 场景优化算法模块
 *   - 十字路口拐点检测
 *   - 最小二乘拟合 + 补线
 *   - 其他场景优化（待扩展）
 */

#ifndef SCENE_OPTIMIZATION_ALGORITHM_H
#define SCENE_OPTIMIZATION_ALGORITHM_H

#include "config.h"

// ==================== 公开接口 ====================

/**
 * 十字路口检测与补线
 * 调用时机：每帧 mc_image_process() 寻线完成后调用
 *   Scene_FindCrossTurnPoint();   // 第一步：检测四个拐点
 *   Scene_CrossLineRepair();      // 第二步：判断条件，拟合补线
 */

/** 第一步：拐点检测 —— 用差分法找到左/右边界上的四个突变拐点 */
void Scene_FindCrossTurnPoint(void);

/** 第二步：十字补线触发与最小二乘拟合 */
void Scene_CrossLineRepair(void);

/** 设置弯道模式标志（guai=1 时禁止十字补线） */
void Scene_SetCurveMode(uint8 is_curve);

#endif // SCENE_OPTIMIZATION_ALGORITHM_H
