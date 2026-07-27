/*
 * General_algorithm.c
 *
 * 通用位置式 PD：
 *   P = Kp * error
 *   D = Kd * (error - last_error)，并对 D 项做一阶低通滤波
 *   output = limit(P + D)
 */

#include "General_algorithm.h"

static float general_limit_float(float value, float limit)
{
    if (value > limit) return limit;
    if (value < -limit) return -limit;
    return value;
}

void General_PD_Init(tag_PD_T *pd, float kp, float kd, float alpha, float max_out)
{
    if (pd == 0) return;

    General_PD_Update(pd, kp, kd, alpha, max_out);
    General_PD_Clear(pd);
}

void General_PD_Update(tag_PD_T *pd, float kp, float kd, float alpha, float max_out)
{
    if (pd == 0) return;

    if (kp < 0.0f) kp = 0.0f;
    if (kd < 0.0f) kd = 0.0f;
    if (alpha < 0.0f) alpha = 0.0f;
    if (alpha > 1.0f) alpha = 1.0f;
    if (max_out < 0.0f) max_out = 0.0f;

    pd->fKp = kp;
    pd->fKd = kd;
    pd->alpha = alpha;
    pd->fMax_Out = max_out;
    pd->fCtrl_Out = general_limit_float(pd->fCtrl_Out, pd->fMax_Out);
}

float General_PD_Calculate(tag_PD_T *pd, float error)
{
    float raw_dout;

    if (pd == 0) return 0.0f;

    pd->fLast_Error = pd->fError;
    pd->fError = error;
    pd->fPout = pd->fKp * pd->fError;

    // 清空或刚进入巡线后的第一帧不计算差分，避免 D 项突然冲击电机。
    if (!pd->initialized)
    {
        raw_dout = 0.0f;
        pd->initialized = 1;
    }
    else
    {
        raw_dout = pd->fKd * (pd->fError - pd->fLast_Error);
    }

    pd->fDout = pd->alpha * raw_dout
              + (1.0f - pd->alpha) * pd->fDout;
    pd->fCtrl_Out = general_limit_float(
        pd->fPout + pd->fDout, pd->fMax_Out);

    return pd->fCtrl_Out;
}

void General_PD_Clear(tag_PD_T *pd)
{
    if (pd == 0) return;

    pd->fError = 0.0f;
    pd->fLast_Error = 0.0f;
    pd->fPout = 0.0f;
    pd->fDout = 0.0f;
    pd->fCtrl_Out = 0.0f;
    pd->initialized = 0;
}
