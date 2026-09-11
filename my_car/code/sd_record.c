/*
 * Author: LiuRuiKai
 * Date: 2026-07-31
 *
 * sd_record.c
 *
 * SD卡训练数据记录与串口回放。
 *
 * 存储布局（每扇区512字节）：
 *   sector 0                  : 本次记录头（含有效帧数和CRC32）
 *   sector 1 .. 10000        : 最多2000帧，每帧固定5扇区
 *   SD卡末尾第2~5扇区         : Stable/Fast/Other/Max参数（本模块绝不访问）
 *
 * 每帧内容：
 *   帧头 + 1bit二值图 + 左/右边界和中线 + 运行数据 + 填充 + CRC32。
 * 图像宽高写入记录头，后续改成186列时只需同步修改头文件中的宽度宏。
 *
 * 回放协议：
 *   先发512字节记录头；每帧按"SDFR"+帧号+帧数据(2560B)发送，每帧发两份
 *   供上位机择优校验（单向发送，不依赖上位机回复）。
 */

#include "sd_record.h"
#include "my_sd_card.h"
#include "Motion Control.h"
#include "config.h"
#include "menu.h"

#include <string.h>
#include <stdio.h>

#define RECORD_HEADER_MAGIC       (0x4E555253u)  /* 记录头魔数（小端字节序，即字符串 "SRUN"） */
#define RECORD_FRAME_MAGIC        (0x454D5246u)  /* 单帧魔数（小端字节序，即字符串 "FRME"） */
#define RECORD_VERSION            (0x0005u)  /* v5：运行数据区新增左右速度环积分I项 */
#define RECORD_HEADER_CRC_OFFSET  (SD_BLOCK_SIZE - 4u)              /* 记录头 CRC 存放在扇区最后 4 字节 */
#define RECORD_FRAME_BYTES        (SD_RECORD_FRAME_SECTORS * SD_BLOCK_SIZE)  /* 单帧总字节数（5×512） */
#define RECORD_FRAME_CRC_OFFSET   (RECORD_FRAME_BYTES - 4u)         /* 每帧 CRC 存放在帧数据最后 4 字节 */
#define RECORD_FRAME_HEADER_SIZE  (40u)     /* 每帧固定帧头长度（字节） */
#define RECORD_IMAGE_BYTES        ((SD_RECORD_IMAGE_W * SD_RECORD_IMAGE_H + 7u) / 8u)  /* 二值图按位打包后的字节数 */
#define RECORD_LINE_BYTES         (SD_RECORD_IMAGE_H * 3u)          /* 左边界+右边界+中线，每行各占 1 字节 */
#define RECORD_RUNTIME_BYTES      (57u)     /* 帧内运行数据区长度 */
#define RECORD_RUNTIME_OFFSET     (RECORD_FRAME_HEADER_SIZE + RECORD_IMAGE_BYTES + RECORD_LINE_BYTES)  /* 运行数据区相对帧首的偏移 */
#define RECORD_PACKET_HEADER_SIZE (8u)     /* 单向回放包帧头："SDFR"+帧号(4B小端) */
#define RECORD_FRAME_COPIES       (2u)     /* 每帧发送两份，供上位机择优校验 */

/* 编译期约束：记录尺寸必须与摄像头一致，且单帧数据不能超出5个扇区。 */
_Static_assert(SD_RECORD_IMAGE_W == MC_IMAGE_W, "SD record width must match camera");
_Static_assert(SD_RECORD_IMAGE_H == MC_IMAGE_H, "SD record height must match camera");
_Static_assert(RECORD_RUNTIME_OFFSET + RECORD_RUNTIME_BYTES <= RECORD_FRAME_CRC_OFFSET,
               "SD record payload exceeds five sectors");

static uint8 g_record_buffer[RECORD_FRAME_BYTES];      /* 单帧打包/读写共用缓冲区（2560字节） */
static volatile uint32 g_record_timestamp_ms;          /* 记录时间戳（5ms中断累加，单位ms） */
static uint32 g_record_frames;                         /* 本次记录已成功写入的帧数 */
static volatile uint8 g_recording;                     /* 1=正在写帧 */
static volatile uint8 g_record_session;                /* 1=本次记录会话有效（含待停止状态） */
static volatile uint8 g_stop_pending;                  /* 1=有停止请求待主循环处理（写记录头） */
static volatile SDRecordStopReason g_stop_reason;      /* 停止原因（用户/丢线/超时） */
static SDRecordState g_record_state = SD_RECORD_STATE_READY;  /* 记录状态机 */

/** 小端方式写入 16 位无符号整数：低位在前，高位在后。 */
static void put_u16(uint8 *p, uint16 v)
{
    p[0] = (uint8)v;
    p[1] = (uint8)(v >> 8);
}

/** 小端方式写入 16 位有符号整数（直接复用无符号写入）。 */
static void put_i16(uint8 *p, int16 v)
{
    put_u16(p, (uint16)v);
}

/** 小端方式写入 32 位无符号整数。 */
static void put_u32(uint8 *p, uint32 v)
{
    p[0] = (uint8)v;
    p[1] = (uint8)(v >> 8);
    p[2] = (uint8)(v >> 16);
    p[3] = (uint8)(v >> 24);
}

/** 小端方式读取 16 位无符号整数。 */
static uint16 get_u16(const uint8 *p)
{
    return (uint16)((uint16)p[0] | ((uint16)p[1] << 8));
}

/** 小端方式读取 32 位无符号整数。 */
static uint32 get_u32(const uint8 *p)
{
    return (uint32)p[0]
         | ((uint32)p[1] << 8)
         | ((uint32)p[2] << 16)
         | ((uint32)p[3] << 24);
}

/** 按内存原样写入 float（逐字节拷贝，与上位机解析约定一致）。 */
static void put_float(uint8 *p, float value)
{
    memcpy(p, &value, sizeof(value));
}

/**
 * 计算标准 CRC32 校验值（多项式 0xEDB88320）。
 * 用于记录头和单帧数据的一致性校验；写卡后在回放/加载时重新计算比对。
 */
static uint32 record_crc32(const uint8 *data, uint32 length)
{
    uint32 crc = 0xFFFFFFFFu;
    uint32 i;
    uint8 bit;

    for(i = 0; i < length; i++)
    {
        crc ^= data[i];
        for(bit = 0; bit < 8; bit++)
            crc = (crc >> 1) ^ ((crc & 1u) ? 0xEDB88320u : 0u);
    }
    return ~crc;
}

/**
 * 检查 SD 卡是否有足够空间开始新记录。
 * 要求卡片总扇区数 > 记录区预留扇区数 + 5（卡尾 Stable、Fast、Other、Max 参数扇区）。
 */
static uint8 record_card_has_space(void)
{
    uint32 blocks = sd_get_block_count();

    /* 至少给卡尾demo、Stable、Fast、Other、Max保留5个扇区。 */
    return (blocks > SD_RECORD_RESERVED_SECTORS + 5u) ? 1u : 0u;
}

/**
 * 写记录头（0 号扇区）。
 * 包含魔数、版本、图像尺寸、每帧扇区数、帧率、有效帧数和运行状态等，
 * 末尾 4 字节为 CRC32。只在帧数据写成功后更新，断电时帧数只指向完整帧。
 */
static uint8 record_write_header(SDRecordState state)
{
    uint32 crc;

    memset(g_record_buffer, 0xFF, SD_BLOCK_SIZE);   // 未用区域全部填充 0xFF
    /* 记录头字段布局（偏移 0~47）：上位机按此偏移解析 */
    put_u32(&g_record_buffer[0],  RECORD_HEADER_MAGIC);  // 偏移0：魔数 "SRUN"
    put_u16(&g_record_buffer[4],  RECORD_VERSION);       // 偏移4：记录格式版本号
    put_u16(&g_record_buffer[6],  SD_BLOCK_SIZE);        // 偏移6：扇区大小（512）
    put_u16(&g_record_buffer[8],  SD_RECORD_IMAGE_W);    // 偏移8：记录图像宽度
    put_u16(&g_record_buffer[10], SD_RECORD_IMAGE_H);    // 偏移10：记录图像高度
    put_u16(&g_record_buffer[12], SD_RECORD_FRAME_SECTORS); // 偏移12：每帧扇区数
    put_u16(&g_record_buffer[14], SD_RECORD_FPS);        // 偏移14：记录帧率
    put_u32(&g_record_buffer[16], SD_RECORD_MAX_FRAMES); // 偏移16：最大帧数
    put_u32(&g_record_buffer[20], g_record_frames);      // 偏移20：当前有效帧数（断电安全关键字段）
    put_u32(&g_record_buffer[24], (uint32)state);        // 偏移24：记录结束状态（REC/STOP/LINE_LOST等）
    put_u16(&g_record_buffer[28], RECORD_FRAME_HEADER_SIZE); // 偏移28：帧头长度
    put_u16(&g_record_buffer[30], RECORD_RUNTIME_BYTES);     // 偏移30：帧内运行数据区长度
    put_u32(&g_record_buffer[32], RECORD_IMAGE_BYTES);       // 偏移32：二值图字节数
    put_u32(&g_record_buffer[36], RECORD_LINE_BYTES);        // 偏移36：三条线数据字节数
    put_u32(&g_record_buffer[40], SD_RECORD_DATA_START);     // 偏移40：帧数据起始扇区号
    put_u32(&g_record_buffer[44], SD_RECORD_RESERVED_SECTORS); // 偏移44：记录区预留总扇区数

    crc = record_crc32(g_record_buffer, RECORD_HEADER_CRC_OFFSET); // 对前面所有字段算CRC
    put_u32(&g_record_buffer[RECORD_HEADER_CRC_OFFSET], crc);      // 存入扇区末尾4字节

    IWDG_ReloadCounter();               // 写卡耗时较长，先喂狗防复位
    return sd_write_sector(g_record_buffer, 0, 1);  // 写入0号扇区（1个扇区）
}

/** 把列号限制在 [0, 图像宽度-1] 内，防止越界写入 SD 记录。 */
static uint8 clamp_line_x(int16 x)
{
    if(x < 0) return 0;
    if(x >= (int16)SD_RECORD_IMAGE_W) return (uint8)(SD_RECORD_IMAGE_W - 1u);
    return (uint8)x;
}

/**
 * 把一帧巡线结果打包进单帧缓冲区：
 *   帧头 + 二值图（每像素 1bit，1=白） + 左/右边界与中线 + 运行数据 + CRC32。
 * 数据来自 MotionControlStatus 与全局边界/中线数组。
 */
static void record_pack_frame(const MotionControlStatus *status)
{
    uint32 image_bit = 0;
    uint32 image_offset = RECORD_FRAME_HEADER_SIZE;
    uint32 line_offset = image_offset + RECORD_IMAGE_BYTES;
    uint32 runtime_offset = RECORD_RUNTIME_OFFSET;
    uint32 row;
    uint32 col;
    uint32 crc;

    memset(g_record_buffer, 0xFF, RECORD_FRAME_BYTES);
    memset(&g_record_buffer[image_offset], 0, RECORD_IMAGE_BYTES);

    put_u32(&g_record_buffer[0], RECORD_FRAME_MAGIC);
    put_u16(&g_record_buffer[4], RECORD_VERSION);
    put_u16(&g_record_buffer[6], RECORD_FRAME_HEADER_SIZE);
    put_u32(&g_record_buffer[8], g_record_frames);
    put_u32(&g_record_buffer[12], g_record_timestamp_ms);
    put_u16(&g_record_buffer[16], SD_RECORD_IMAGE_W);
    put_u16(&g_record_buffer[18], SD_RECORD_IMAGE_H);
    put_u16(&g_record_buffer[20], RECORD_IMAGE_BYTES);
    put_u16(&g_record_buffer[22], RECORD_LINE_BYTES);
    put_u16(&g_record_buffer[24], RECORD_RUNTIME_BYTES);
    put_u16(&g_record_buffer[26], 0);
    put_u32(&g_record_buffer[28],
            RECORD_IMAGE_BYTES + RECORD_LINE_BYTES + RECORD_RUNTIME_BYTES);
    put_u32(&g_record_buffer[32], image_offset);
    put_u32(&g_record_buffer[36], runtime_offset);

    /*
     * 二值图按行、从低位到高位打包：1=白色赛道，0=黑色背景。
     * processed_image 保存的是未滤波灰度图，并未被 Otsu 原地改写；
     * 必须使用本帧阈值比较，不能仅判断灰度值是否非零。
     */
    for(row = 0; row < SD_RECORD_IMAGE_H; row++)
    {
        for(col = 0; col < SD_RECORD_IMAGE_W; col++, image_bit++)
        {
            if(status->processed_image[row * SD_RECORD_IMAGE_W + col]
               > status->otsu_threshold)
                g_record_buffer[image_offset + (image_bit >> 3)]
                    |= (uint8)(1u << (image_bit & 7u));
        }
    }

    for(row = 0; row < SD_RECORD_IMAGE_H; row++)
    {
        g_record_buffer[line_offset + row] =
            clamp_line_x(g_left_edge[row]);
        g_record_buffer[line_offset + SD_RECORD_IMAGE_H + row] =
            clamp_line_x(g_right_edge[row]);
        g_record_buffer[line_offset + SD_RECORD_IMAGE_H * 2u + row] =
            clamp_line_x(g_center_line[row]);
    }

    put_i16(&g_record_buffer[runtime_offset + 0], status->deviation);
    put_i16(&g_record_buffer[runtime_offset + 2], status->motor_left);
    put_i16(&g_record_buffer[runtime_offset + 4], status->motor_right);
    g_record_buffer[runtime_offset + 6] = (uint8)status->road_type;
    g_record_buffer[runtime_offset + 7] = status->otsu_threshold;
    g_record_buffer[runtime_offset + 8] = status->line_valid;
    g_record_buffer[runtime_offset + 9] = status->cross_active;
    g_record_buffer[runtime_offset + 10] = status->near_avg;
    /* 原预留字节记录本帧实际控制所用目标行，供上位机同步显示。 */
    g_record_buffer[runtime_offset + 11] = (uint8)g_mc_aim_row;
    put_float(&g_record_buffer[runtime_offset + 12], status->pd_output);
    put_float(&g_record_buffer[runtime_offset + 16], status->gyro_output);
    put_float(&g_record_buffer[runtime_offset + 20], status->lock_row);
    put_float(&g_record_buffer[runtime_offset + 24], status->gyro_z);
    put_u32(&g_record_buffer[runtime_offset + 28], g_record_frames);
    g_record_buffer[runtime_offset + 32] = status->diag_state;
    put_i16(&g_record_buffer[runtime_offset + 33], status->encoder_left_speed);
    put_i16(&g_record_buffer[runtime_offset + 35], status->encoder_right_speed);
    put_i16(&g_record_buffer[runtime_offset + 37], status->target_speed_left);
    put_i16(&g_record_buffer[runtime_offset + 39], status->target_speed_right);
    put_float(&g_record_buffer[runtime_offset + 41], status->speed_pi_left);
    put_float(&g_record_buffer[runtime_offset + 45], status->speed_pi_right);
    put_float(&g_record_buffer[runtime_offset + 49], status->speed_i_left);
    put_float(&g_record_buffer[runtime_offset + 53], status->speed_i_right);

    crc = record_crc32(g_record_buffer, RECORD_FRAME_CRC_OFFSET);
    put_u32(&g_record_buffer[RECORD_FRAME_CRC_OFFSET], crc);
}

/** 开始一次新记录：清空帧数/时间戳，先写"0帧"记录头；失败返回1。 */
uint8 SDRecord_Start(void)
{
    g_recording = 0;
    g_record_session = 0;
    g_stop_pending = 0;
    g_record_frames = 0;
    g_record_timestamp_ms = 0;

    if(!record_card_has_space())
    {
        g_record_state = SD_RECORD_STATE_ERROR;
        return 1;
    }

    /* 先把有效帧数写成0，旧的较长记录即使仍在数据区也不会被读取。 */
    g_record_state = SD_RECORD_STATE_REC;
    if(record_write_header(g_record_state) != 0)
    {
        g_record_state = SD_RECORD_STATE_ERROR;
        return 1;
    }

    g_record_session = 1;
    g_recording = 1;
    return 0;
}

/** 主循环服务：处理待执行的停止请求，把最终状态写入记录头（不能放中断）。 */
void SDRecord_Service(void)
{
    SDRecordState final_state;

    if(!g_stop_pending) return;

    if(g_stop_reason == SD_RECORD_STOP_LINE_LOST)
        final_state = SD_RECORD_STATE_LINE_LOST;
    else if(g_stop_reason == SD_RECORD_STOP_TIMEOUT)
        final_state = SD_RECORD_STATE_TIMEOUT;
    else
        final_state = SD_RECORD_STATE_STOP;

    g_stop_pending = 0;
    g_recording = 0;
    g_record_session = 0;
    g_record_state = final_state;
    if(record_write_header(final_state) != 0)
        g_record_state = SD_RECORD_STATE_ERROR;
}

/**
 * 主循环每处理完一帧图像后调用（Record Run 进行中）：
 *   打包当前帧 → 写5扇区帧数据 → 成功后再更新1扇区记录头。
 * 未在记录中时立即返回；帧数写满后置 FULL 状态并停止记录。
 */
void SDRecord_OnProcessedFrame(void)
{
    MotionControlStatus status;
    uint32 sector;

    if(!g_recording) return;

    /* 已达最大帧数：停止记录，写入 FULL 状态头。 */
    if(g_record_frames >= SD_RECORD_MAX_FRAMES)
    {
        g_recording = 0;
        g_record_state = SD_RECORD_STATE_FULL;
        if(record_write_header(g_record_state) != 0)
            g_record_state = SD_RECORD_STATE_ERROR;
        return;
    }

    /* 采集当前帧状态（图像+偏差+控制量），与图像同回合，保证数据对齐。 */
    MotionControl_GetStatus(&status);
    if(status.processed_image == NULL) return;

    record_pack_frame(&status);
    sector = SD_RECORD_DATA_START + g_record_frames * SD_RECORD_FRAME_SECTORS;

    IWDG_ReloadCounter();
    if(sd_write_sector(g_record_buffer, sector, SD_RECORD_FRAME_SECTORS) != 0)
    {
        g_recording = 0;
        g_record_state = SD_RECORD_STATE_ERROR;
        record_write_header(g_record_state);
        return;
    }

    g_record_frames++;
    if(g_record_frames >= SD_RECORD_MAX_FRAMES)
    {
        g_recording = 0;
        g_record_state = SD_RECORD_STATE_FULL;
        record_write_header(g_record_state);
    }
    else if((g_record_frames % 60u) == 0u)
    {
        /* 定期（约1秒）刷新一次记录头，避免每帧擦写0号扇区引发SD卡内部GC阻塞与坏帧 */
        record_write_header(g_record_state);
    }
}

/** 5ms控制中断调用：记录会话期间累加时间戳，不访问SD卡。 */
void SDRecord_OnControlTick(void)
{
    if(g_record_session)
        g_record_timestamp_ms += 5u;
}

/** 用户主动结束记录（Record Run 退出时调用），停止原因=用户。 */
void SDRecord_Stop(void)
{
    if(!g_record_session && !g_recording) return;
    g_stop_reason = SD_RECORD_STOP_USER;
    g_stop_pending = 1;
    SDRecord_Service();
}

/** 控制中断/超时/丢线时通知停止：仅置标志，实际写记录头放到主循环。 */
void SDRecord_NotifyControlStop(SDRecordStopReason reason)
{
    if(!g_record_session) return;
    g_recording = 0;
    g_stop_reason = reason;
    g_stop_pending = 1;
}

/** 查询记录状态（Record Run 页面显示帧数/时间戳/状态用）。 */
void SDRecord_GetStatus(SDRecordStatus *status)
{
    if(status == NULL) return;
    status->frames = g_record_frames;
    status->timestamp_ms = g_record_timestamp_ms;
    status->state = g_record_state;
    status->session_active = g_record_session;
    status->recording = g_recording;
}

/**
 * 校验记录头合法性：魔数、版本、图像尺寸、每帧扇区数及 CRC32。
 * 校验通过后通过指针返回记录头中保存的有效帧数。
 */
static uint8 record_header_valid(const uint8 *header, uint32 *frames)
{
    uint32 saved_crc;
    uint32 calc_crc;
    uint32 count;

    if(get_u32(&header[0]) != RECORD_HEADER_MAGIC) return 0;
    if(get_u16(&header[4]) != RECORD_VERSION) return 0;
    if(get_u16(&header[8]) != SD_RECORD_IMAGE_W) return 0;
    if(get_u16(&header[10]) != SD_RECORD_IMAGE_H) return 0;
    if(get_u16(&header[12]) != SD_RECORD_FRAME_SECTORS) return 0;

    saved_crc = get_u32(&header[RECORD_HEADER_CRC_OFFSET]);
    calc_crc = record_crc32(header, RECORD_HEADER_CRC_OFFSET);
    if(saved_crc != calc_crc) return 0;

    count = get_u32(&header[20]);
    if(count > SD_RECORD_MAX_FRAMES) return 0;
    *frames = count;
    return 1;
}

/**
 * 校验单帧数据合法性：魔数、版本、帧序号及 CRC32。
 * 回放时逐帧校验，防止损坏数据被当作有效帧发送。
 */
static uint8 record_frame_valid(const uint8 *frame, uint32 index)
{
    if(get_u32(&frame[0]) != RECORD_FRAME_MAGIC) return 0;
    if(get_u16(&frame[4]) != RECORD_VERSION) return 0;
    if(get_u32(&frame[8]) != index) return 0;
    return get_u32(&frame[RECORD_FRAME_CRC_OFFSET])
        == record_crc32(frame, RECORD_FRAME_CRC_OFFSET);
}

/* 等待 UART3 最后一个字节真正移出发送移位寄存器，再切到接收等待。 */
static void record_uart_wait_tx_complete(void)
{
    while((((USART_TypeDef *)uart_index[UART_3])->STATR & USART_FLAG_TC) == 0)
    {
    }
}

/** 单向发送一帧：包头发"SDFR"+帧号，随后跟完整帧数据；每帧发两份供上位机择优。 */
static void record_send_frame_copies(const uint8 *frame, uint32 index)
{
    uint8 packet_header[RECORD_PACKET_HEADER_SIZE];
    uint8 copy;

    packet_header[0] = 'S';
    packet_header[1] = 'D';
    packet_header[2] = 'F';
    packet_header[3] = 'R';
    put_u32(&packet_header[4], index);

    for(copy = 0; copy < RECORD_FRAME_COPIES; copy++)
    {
        uart_write_buffer(UART_3, packet_header, RECORD_PACKET_HEADER_SIZE);
        uart_write_buffer(UART_3, frame, RECORD_FRAME_BYTES);
    }
}

/** 回放进度显示：OLED 上显示已发送帧数、百分比和当前状态。 */
static void playback_show(const char *state, uint32 sent, uint32 total)
{
    char line[22];
    uint32 percent = total ? sent * 100u / total : 0u;

    oled_clear();
    oled_show_string(0, 0, "Playback");
    snprintf(line, sizeof(line), "Send %lu/%lu",
             (unsigned long)sent, (unsigned long)total);
    oled_show_string(0, 2, line);
    snprintf(line, sizeof(line), "%lu%%",
             (unsigned long)percent);
    oled_show_string(0, 4, line);
    oled_show_string(0, 6, (char *)state);
}

/**
 * 把 SD 卡中本次有效记录通过 UART3（B10/B11，921600 波特率）发送给上位机。
 * 先发送 512 字节记录头，再逐帧校验并发送；按 K6 键可随时中止。
 * 结束后恢复原调试串口。
 */
void SDRecord_Playback(void)
{
    uint32 total = 0;
    uint32 i;
    uint32 skipped = 0;
    uint8 aborted = 0;

    MotionControl_Stop();
    SDRecord_Stop();
    SDRecord_Service();

    IWDG_ReloadCounter();
    if(sd_read_sector(g_record_buffer, 0, 1) != 0
       || !record_header_valid(g_record_buffer, &total))
    {
        playback_show("NO DATA", 0, 0);
        for(i = 0; i < 25; i++)
        {
            IWDG_ReloadCounter();
            system_delay_ms(100);
        }
        return;
    }

    playback_show("SENDING", 0, total);
    uart_rx_interrupt(UART_3, 0);
    uart_init(UART_3, SD_RECORD_UART_BAUD,
              UART3_MAP0_TX_B10, UART3_MAP0_RX_B11);

    /* 单向发送记录头；后续每帧自带同步标记，不依赖电脑回复。 */
    uart_write_buffer(UART_3, g_record_buffer, SD_BLOCK_SIZE);

    for(i = 0; i < total; i++)
    {
        uint32 sector = SD_RECORD_DATA_START + i * SD_RECORD_FRAME_SECTORS;

        if(key_scan() == 6)
        {
            aborted = 1;
            break;
        }

        IWDG_ReloadCounter();
        if(sd_read_sector(g_record_buffer, sector, SD_RECORD_FRAME_SECTORS) != 0
           || !record_frame_valid(g_record_buffer, i))
        {
            skipped++;
            continue; /* 损坏帧跳过继续发送后续帧，上位机自带缺失帧容错与分析 */
        }

        record_send_frame_copies(g_record_buffer, i);
        IWDG_ReloadCounter();
        if((i % 5u) == 4u || i + 1u == total)
            playback_show("SENDING", i + 1u, total);
    }

    /* 回放结束后恢复原调试串口，便于后续断言和调试输出。 */
    record_uart_wait_tx_complete();
    debug_init();

    if(aborted)
        playback_show("STOPPED", i, total);
    else if(skipped > 0)
    {
        char msg[16];
        snprintf(msg, sizeof(msg), "SKIP %lu", (unsigned long)skipped);
        playback_show(msg, total - skipped, total);
    }
    else
        playback_show("DONE", total, total);

    for(i = 0; i < 25; i++)
    {
        IWDG_ReloadCounter();
        system_delay_ms(100);
    }
}
