/*
 * General_algorithm.h
 *
 * 通用控制算法模块。
 * 当前提供位置式 PD，后续其他通用算法也统一放在本模块中。
 */

#ifndef CODE_GENERAL_ALGORITHM_H_
#define CODE_GENERAL_ALGORITHM_H_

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
