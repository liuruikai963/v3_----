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
 *   SD卡末尾第2/3扇区         : Stable/Fast参数（本模块绝不访问）
 *
 * 每帧内容：
 *   帧头 + 1bit二值图 + 左/右边界和中线 + 运行数据 + 填充 + CRC32。
 * 图像宽高写入记录头，后续改成186列时只需同步修改头文件中的宽度宏。
 */

#include "sd_record.h"
#include "my_sd_card.h"
#include "Motion Control.h"
#include "config.h"
#include "menu.h"

#include <string.h>
#include <stdio.h>

#define RECORD_HEADER_MAGIC       (0x4E555253u)  /* little-endian bytes: "SRUN" */
#define RECORD_FRAME_MAGIC        (0x454D5246u)  /* little-endian bytes: "FRME" */
#define RECORD_VERSION            (0x0001u)
#define RECORD_HEADER_CRC_OFFSET  (SD_BLOCK_SIZE - 4u)
#define RECORD_FRAME_BYTES        (SD_RECORD_FRAME_SECTORS * SD_BLOCK_SIZE)
#define RECORD_FRAME_CRC_OFFSET   (RECORD_FRAME_BYTES - 4u)
#define RECORD_FRAME_HEADER_SIZE  (40u)
#define RECORD_IMAGE_BYTES        ((SD_RECORD_IMAGE_W * SD_RECORD_IMAGE_H + 7u) / 8u)
#define RECORD_LINE_BYTES         (SD_RECORD_IMAGE_H * 3u)
#define RECORD_RUNTIME_BYTES      (32u)
#define RECORD_RUNTIME_OFFSET     (RECORD_FRAME_HEADER_SIZE + RECORD_IMAGE_BYTES + RECORD_LINE_BYTES)

_Static_assert(SD_RECORD_IMAGE_W == MC_IMAGE_W, "SD record width must match camera");
_Static_assert(SD_RECORD_IMAGE_H == MC_IMAGE_H, "SD record height must match camera");
_Static_assert(RECORD_RUNTIME_OFFSET + RECORD_RUNTIME_BYTES <= RECORD_FRAME_CRC_OFFSET,
               "SD record payload exceeds five sectors");

static uint8 g_record_buffer[RECORD_FRAME_BYTES];
static volatile uint32 g_record_timestamp_ms;
static uint32 g_record_frames;
static volatile uint8 g_recording;
static volatile uint8 g_record_session;
static volatile uint8 g_stop_pending;
static volatile SDRecordStopReason g_stop_reason;
static SDRecordState g_record_state = SD_RECORD_STATE_READY;

static void put_u16(uint8 *p, uint16 v)
{
    p[0] = (uint8)v;
    p[1] = (uint8)(v >> 8);
}

static void put_i16(uint8 *p, int16 v)
{
    put_u16(p, (uint16)v);
}

static void put_u32(uint8 *p, uint32 v)
{
    p[0] = (uint8)v;
    p[1] = (uint8)(v >> 8);
    p[2] = (uint8)(v >> 16);
    p[3] = (uint8)(v >> 24);
}

static uint16 get_u16(const uint8 *p)
{
    return (uint16)((uint16)p[0] | ((uint16)p[1] << 8));
}

static uint32 get_u32(const uint8 *p)
{
    return (uint32)p[0]
         | ((uint32)p[1] << 8)
         | ((uint32)p[2] << 16)
         | ((uint32)p[3] << 24);
}

static void put_float(uint8 *p, float value)
{
    memcpy(p, &value, sizeof(value));
}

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

static uint8 record_card_has_space(void)
{
    uint32 blocks = sd_get_block_count();

    /* 至少给卡尾demo、Stable、Fast保留3个扇区。 */
    return (blocks > SD_RECORD_RESERVED_SECTORS + 3u) ? 1u : 0u;
}

static uint8 record_write_header(SDRecordState state)
{
    uint32 crc;

    memset(g_record_buffer, 0xFF, SD_BLOCK_SIZE);
    put_u32(&g_record_buffer[0], RECORD_HEADER_MAGIC);
    put_u16(&g_record_buffer[4], RECORD_VERSION);
    put_u16(&g_record_buffer[6], SD_BLOCK_SIZE);
    put_u16(&g_record_buffer[8], SD_RECORD_IMAGE_W);
    put_u16(&g_record_buffer[10], SD_RECORD_IMAGE_H);
    put_u16(&g_record_buffer[12], SD_RECORD_FRAME_SECTORS);
    put_u16(&g_record_buffer[14], SD_RECORD_FPS);
    put_u32(&g_record_buffer[16], SD_RECORD_MAX_FRAMES);
    put_u32(&g_record_buffer[20], g_record_frames);
    put_u32(&g_record_buffer[24], (uint32)state);
    put_u16(&g_record_buffer[28], RECORD_FRAME_HEADER_SIZE);
    put_u16(&g_record_buffer[30], RECORD_RUNTIME_BYTES);
    put_u32(&g_record_buffer[32], RECORD_IMAGE_BYTES);
    put_u32(&g_record_buffer[36], RECORD_LINE_BYTES);
    put_u32(&g_record_buffer[40], SD_RECORD_DATA_START);
    put_u32(&g_record_buffer[44], SD_RECORD_RESERVED_SECTORS);

    crc = record_crc32(g_record_buffer, RECORD_HEADER_CRC_OFFSET);
    put_u32(&g_record_buffer[RECORD_HEADER_CRC_OFFSET], crc);

    IWDG_ReloadCounter();
    return sd_write_sector(g_record_buffer, 0, 1);
}

static uint8 clamp_line_x(int16 x)
{
    if(x < 0) return 0;
    if(x >= (int16)SD_RECORD_IMAGE_W) return (uint8)(SD_RECORD_IMAGE_W - 1u);
    return (uint8)x;
}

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
     * processed_image 保存的是 3×3 滤波后的灰度图，并未被 Otsu 原地改写；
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
    put_float(&g_record_buffer[runtime_offset + 20], status->slope);
    put_float(&g_record_buffer[runtime_offset + 24], status->gyro_z);
    put_u32(&g_record_buffer[runtime_offset + 28], g_record_frames);

    crc = record_crc32(g_record_buffer, RECORD_FRAME_CRC_OFFSET);
    put_u32(&g_record_buffer[RECORD_FRAME_CRC_OFFSET], crc);
}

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

void SDRecord_OnProcessedFrame(void)
{
    MotionControlStatus status;
    uint32 sector;

    if(!g_recording) return;

    if(g_record_frames >= SD_RECORD_MAX_FRAMES)
    {
        g_recording = 0;
        g_record_state = SD_RECORD_STATE_FULL;
        if(record_write_header(g_record_state) != 0)
            g_record_state = SD_RECORD_STATE_ERROR;
        return;
    }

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
    }
    /* 帧数据成功后才更新头：突然断电时，头中的帧数只指向完整帧。 */
    if(record_write_header(g_record_state) != 0)
    {
        g_recording = 0;
        g_record_state = SD_RECORD_STATE_ERROR;
    }
}

void SDRecord_OnControlTick(void)
{
    if(g_record_session)
        g_record_timestamp_ms += 5u;
}

void SDRecord_Stop(void)
{
    if(!g_record_session && !g_recording) return;
    g_stop_reason = SD_RECORD_STOP_USER;
    g_stop_pending = 1;
    SDRecord_Service();
}

void SDRecord_NotifyControlStop(SDRecordStopReason reason)
{
    if(!g_record_session) return;
    g_recording = 0;
    g_stop_reason = reason;
    g_stop_pending = 1;
}

void SDRecord_GetStatus(SDRecordStatus *status)
{
    if(status == NULL) return;
    status->frames = g_record_frames;
    status->timestamp_ms = g_record_timestamp_ms;
    status->state = g_record_state;
    status->session_active = g_record_session;
    status->recording = g_recording;
}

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

static uint8 record_frame_valid(const uint8 *frame, uint32 index)
{
    if(get_u32(&frame[0]) != RECORD_FRAME_MAGIC) return 0;
    if(get_u16(&frame[4]) != RECORD_VERSION) return 0;
    if(get_u32(&frame[8]) != index) return 0;
    return get_u32(&frame[RECORD_FRAME_CRC_OFFSET])
        == record_crc32(frame, RECORD_FRAME_CRC_OFFSET);
}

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

void SDRecord_Playback(void)
{
    uint32 total = 0;
    uint32 i;
    uint8 aborted = 0;
    uint8 failed = 0;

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

    /* 先发送512字节记录头，电脑据此取得尺寸、帧数和每帧扇区数。 */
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
            failed = 1;
            break;
        }

        uart_write_buffer(UART_3, g_record_buffer, RECORD_FRAME_BYTES);
        IWDG_ReloadCounter();
        if((i % 5u) == 4u || i + 1u == total)
            playback_show("SENDING", i + 1u, total);
    }

    /* 回放结束后恢复原调试串口，便于后续断言和调试输出。 */
    debug_init();

    if(failed)
        playback_show("SEND FAIL", i, total);
    else if(aborted)
        playback_show("STOPPED", i, total);
    else
        playback_show("DONE", total, total);

    for(i = 0; i < 25; i++)
    {
        IWDG_ReloadCounter();
        system_delay_ms(100);
    }
}
