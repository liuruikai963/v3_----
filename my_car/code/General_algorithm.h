/*
 * General_algorithm.h
 *
 * 通用算法模块。
 * 当前提供基础图像处理算法，后续通用算法也统一放在本模块中。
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
                              int16 *right_max_count,
                              int16 *left_max_col,
                              int16 *right_max_col);


#endif /* CODE_GENERAL_ALGORITHM_H_ */
