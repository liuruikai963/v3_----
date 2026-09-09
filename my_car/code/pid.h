/*
 * pid.h
 *
 *  Created on: 2026年5月3日
 *      Author: 27277
 */

#ifndef CODE_PID_H_
#define CODE_PID_H_

typedef struct
{
    float fCurr_Value;  /* 当前值 */
    float fExp_Value;   /* 设定目标值 */

    float fKp;          /* 比例系数 */
    float fKi;          /* 积分系数 */
    float fKd;          /* 微分系数 */

    float fPout;        /* 比例输出 */
    float fIout;        /* 积分输出 */
    float fDout;        /* 微分输出 */

    float fCtrl_Out;    /* 总控制输出 */
    float fPre_Out;     /* 前一次输出 */

    float fMax_Iout;    /* PID积分限幅 */

    float fDbuf[3];     /* 微分项缓冲数组 0为最新 1上一次 2上上次 */
    float fError[3];    /* 误差缓冲数组 0为最新 1上一次 2上上次 */

    float fMax_Out;     /* PID输出限幅 */

    unsigned char initialized;  /* 0=清零后首帧，本次不产生D项，避免突变 */

}tagPID_T;

typedef struct
{
    float fKp;          /* 比例系数 */
    float fKi;          /* 积分系数 */
    float fKd;          /* 微分系数 */

    float fMax_Iout;    /* PID积分限幅 */
    float fMax_Out;     /* PID输出限幅 */

}PIDInitStruct;


void PID_Init(tagPID_T *_tPid,PIDInitStruct *_tPidInit);
void PID_Update(tagPID_T *_tPid,PIDInitStruct *_tPidInit);
int PID_Add_Calculate(tagPID_T *_tPid,float _fCurrValue,float _fExpValue);
int PID_Location_Calculate(tagPID_T *_tPid,float _fCurrValue,float _fExpValue);
void PID_Clear(tagPID_T *_tPid);


#endif /* CODE_PID_H_ */
