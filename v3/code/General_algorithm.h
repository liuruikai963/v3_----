/*
 * General_algorithm.h
 *
 * 通用算法模块。
 * 当前提供基础图像处理算法和位置式 PD，后续通用算法也统一放在本模块中。
 */

#ifndef CODE_GENERAL_ALGORITHM_H_
#define CODE_GENERAL_ALGORITHM_H_

#include "zf_common_typedef.h"

void AverageFilter3x3(const uint8 *source, uint8 *output,
                      uint16 width, uint16 height);
uint8 OtsuMethod(const uint8 *image, uint16 width, uint16 height);
/**
 * 最长白列搜线。输入灰度图，输出每行左右边界与中线。
 *
 * 左右约定（默认小车视角，勿混淆）：
 *   left  = 小车左边界 = 图像数组大列号侧（col 187 附近），兜底 width-1
 *   right = 小车右边界 = 图像数组小列号侧（col 0 附近），兜底 0
 * 摄像头物理旋转 180° 后，数组左右与小车相反，本函数已在内部镜像处理，
 * 调用方拿到 left/right 即为小车实际左右，无需再交换。
 */
void LongestWhiteColumnSearch(const uint8 *image,
                              uint16 width,
                              uint16 height,
                              uint8 threshold,
                              int16 *left_edge,
                              int16 *right_edge,
                              int16 *center_line,
                              uint8 *left_found,
                              uint8 *right_found,
                              int16 *left_max_count,
                              int16 *right_max_count);

/**
 * 最小二乘拟合 center = slope * row + intercept。
 * center_line[0] 对应 row0，point_count 表示参与拟合的连续中线点数。
 * 返回 1 表示拟合成功，并通过 slope 输出斜率；返回 0 表示输入无效。
 */
uint8 LeastSquaresFit(const int16 *center_line,
                      uint8 point_count,
                      float *slope);

typedef struct
{
    float fKp;          // 比例系数
    float fKd;          // 微分系数

    float fError;       // 本次误差
    float fLast_Error;  // 上次误差

    float fPout;        // 比例项输出
    float fDout;        // 滤波后的微分项输出
    float fCtrl_Out;    // 最终 PD 输出

    float fMax_Out;     // 最终输出绝对值上限
    float alpha;        // D 项低通系数，范围 0~1

    unsigned char initialized; // 0=首次计算，首次不产生 D 项突变
} tag_PD_T;

void General_PD_Init(tag_PD_T *pd, float kp, float kd, float alpha, float max_out);
void General_PD_Update(tag_PD_T *pd, float kp, float kd, float alpha, float max_out);
float General_PD_Calculate(tag_PD_T *pd, float error);
void General_PD_Clear(tag_PD_T *pd);

#endif /* CODE_GENERAL_ALGORITHM_H_ */
