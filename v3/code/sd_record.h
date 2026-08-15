/*
 * Author: LiuRuiKai
 * Date: 2026-07-31
 *
 * sd_record.h
 *
 * 训练巡线记录模块：
 *   1. Record Run 时把二值图、三条线和控制数据按帧写入 SD 卡；
 *   2. Playback 时通过 UART3(B10/B11)发送本次有效记录；
 *   3. 记录区固定从 0 号扇区开始，不占用卡尾 Stable/Fast 参数扇区。
 */

#ifndef CODE_SD_RECORD_H_
#define CODE_SD_RECORD_H_

#include "zf_common_headfile.h"

#define SD_RECORD_IMAGE_W          (188u)   /* 记录图像宽度（与摄像头保持一致） */
#define SD_RECORD_IMAGE_H          (70u)    /* 记录图像高度（与摄像头保持一致） */
#define SD_RECORD_FPS              (60u)    /* 记录帧率（与摄像头实际帧率一致） */
#define SD_RECORD_MAX_SECONDS      (40u)    /* 最大录制时长（秒） */
#define SD_RECORD_MAX_FRAMES       (SD_RECORD_FPS * SD_RECORD_MAX_SECONDS)  /* 最大帧数 = 帧率 × 时长 */
#define SD_RECORD_FRAME_SECTORS    (5u)     /* 每帧占用扇区数（每扇区 512 字节） */
#define SD_RECORD_DATA_START       (1u)     /* 数据区起始扇区（0 号扇区为记录头） */
#define SD_RECORD_RESERVED_SECTORS (1u + SD_RECORD_MAX_FRAMES * SD_RECORD_FRAME_SECTORS)  /* 记录区预留总扇区数 */
#define SD_RECORD_UART_BAUD        (921600u)  /* SD 回放专用高速串口传输 */

typedef enum
{
    SD_RECORD_STATE_READY = 0,
    SD_RECORD_STATE_REC,
    SD_RECORD_STATE_FULL,
    SD_RECORD_STATE_STOP,
    SD_RECORD_STATE_LINE_LOST,
    SD_RECORD_STATE_TIMEOUT,
    SD_RECORD_STATE_ERROR
} SDRecordState;

typedef enum
{
    SD_RECORD_STOP_USER = 0,
    SD_RECORD_STOP_LINE_LOST,
    SD_RECORD_STOP_TIMEOUT
} SDRecordStopReason;

typedef struct
{
    uint32 frames;
    uint32 timestamp_ms;
    SDRecordState state;
    uint8 session_active;
    uint8 recording;
} SDRecordStatus;

/** 开始一次新的训练记录。成功返回0；会把有效帧数清零，因此旧记录自动失效。 */
uint8 SDRecord_Start(void);

/** 主循环调用：完成待写记录头等不能在中断中执行的操作。 */
void SDRecord_Service(void);

/** 主循环在每次图像处理完成后调用；当前未记录时函数立即返回。 */
void SDRecord_OnProcessedFrame(void);

/** 5ms控制中断调用，只更新时间戳，不访问SD卡。 */
void SDRecord_OnControlTick(void);

/** 用户主动结束Record Run。 */
void SDRecord_Stop(void);

/** 超时/丢线时由控制中断通知；仅置标志，实际写卡放到主循环。 */
void SDRecord_NotifyControlStop(SDRecordStopReason reason);

/** 获取Record Run页面需要的帧数与状态。 */
void SDRecord_GetStatus(SDRecordStatus *status);

/** 停车并把SD中的本次有效记录通过UART3发送，返回键可中止。 */
void SDRecord_Playback(void);

#endif /* CODE_SD_RECORD_H_ */
