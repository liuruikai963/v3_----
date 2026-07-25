/*
 * flash.c
 *
 *  Flash 运动控制参数存储模块实现
 *  存储位置：扇区63 页3（地址 0x0803FC00），共 1KB，远离程序代码区
 *
 *  缓冲区 buf[10] 布局（每元素 4 字节）：
 *    [0] = cruise_speed       (float)
 *    [1] = k_steer            (float)
 *    [2] = curve_gain         (float)
 *    [3] = out_track_rows     (float)
 *    [4] = track_threshold    (float)
 *    [5] = auto_run_timeout   (float)
 *    [6] = curve_speed_coef   (float)
 *    [7] = version            (uint32)
 *    [8] = checksum           (uint32, 对 [0]~[6] 的 FNV-1a hash)
 *    [9] = magic              (uint32, 0xDEADBEEF 标记数据有效性)
 */

#include "flash.h"
#include "zf_common_headfile.h"
#include "config.h"

//=================================================== 存储参数 ===================================================
#define FLASH_SAVE_SECTOR    63    // 最后一个扇区
#define FLASH_SAVE_PAGE      3     // 该扇区最后一页
#define FLASH_BUF_SIZE       10    // 缓冲区元素个数
#define FLASH_MAGIC          0xDEADBEEF
#define FLASH_PARAM_VERSION  0x00010006

uint8 flash_params_valid = 0;

static flash_data_union buf[FLASH_BUF_SIZE];

static uint32 mc_param_checksum(void)
{
    uint32 hash = 2166136261u;
    for(uint8 i = 0; i < 7; i++)
    {
        hash ^= buf[i].uint32_type;
        hash *= 16777619u;
    }
    return hash;
}

static uint8 mc_param_values_valid(float speed, float k_steer, float curve_gain,
                                    float out_track, float track_th, float auto_run_time,
                                    float curve_speed_coef)
{
    if(speed != speed || k_steer != k_steer || curve_gain != curve_gain
        || out_track != out_track || track_th != track_th || auto_run_time != auto_run_time
        || curve_speed_coef != curve_speed_coef) return 0;
    if(speed < 0.0f || speed > 100.0f) return 0;
    if(k_steer < 0.01f || k_steer > 2.0f) return 0;
    if(curve_gain < 0.5f || curve_gain > 5.0f) return 0;
    if(out_track < 1.0f || out_track > 100.0f) return 0;
    if(auto_run_time < 1.0f || auto_run_time > 120.0f) return 0;
    if(curve_speed_coef < 0.3f || curve_speed_coef > 1.0f) return 0;
    return 1;
}

//=================================================== API 实现 ===================================================

void mc_param_load_from_flash(void)
{
    if (flash_check(FLASH_SAVE_SECTOR, FLASH_SAVE_PAGE))
    {
        flash_read_page(FLASH_SAVE_SECTOR, FLASH_SAVE_PAGE, (uint32 *)buf, FLASH_BUF_SIZE);

        if (buf[9].uint32_type == FLASH_MAGIC
            && mc_param_values_valid(buf[0].float_type, buf[1].float_type,
                                     buf[2].float_type, buf[3].float_type,
                                     buf[4].float_type, buf[5].float_type,
                                     buf[6].float_type)
            && buf[7].uint32_type == FLASH_PARAM_VERSION
            && buf[8].uint32_type == mc_param_checksum())
        {
            flash_params_valid = 1;
            g_mc_cruise_speed      = (int16)buf[0].float_type;
            g_mc_k_steer           = buf[1].float_type;
            g_mc_curve_gain        = buf[2].float_type;
            g_mc_out_track_rows    = (int16)buf[3].float_type;
            g_mc_track_threshold   = (uint8)buf[4].float_type;
            g_mc_auto_run_timeout  = (int16)buf[5].float_type;
            g_mc_curve_speed_coef  = buf[6].float_type;
            return;
        }
    }
    flash_params_valid = 0;
}

void mc_param_save_to_flash(void)
{
    buf[0].float_type  = (float)g_mc_cruise_speed;
    buf[1].float_type  = g_mc_k_steer;
    buf[2].float_type  = g_mc_curve_gain;
    buf[3].float_type  = (float)g_mc_out_track_rows;
    buf[4].float_type  = (float)g_mc_track_threshold;
    buf[5].float_type  = (float)g_mc_auto_run_timeout;
    buf[6].float_type  = g_mc_curve_speed_coef;
    buf[7].uint32_type = FLASH_PARAM_VERSION;
    buf[8].uint32_type = mc_param_checksum();
    buf[9].uint32_type = FLASH_MAGIC;

    flash_erase_sector(FLASH_SAVE_SECTOR, FLASH_SAVE_PAGE);
    flash_write_page(FLASH_SAVE_SECTOR, FLASH_SAVE_PAGE, (const uint32 *)buf, FLASH_BUF_SIZE);

    flash_params_valid = 1;
}
