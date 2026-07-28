/*
 * flash.c
 *
 *  Flash 运动控制参数存储模块实现
 *  存储位置：扇区63 页3（地址 0x0803FC00），共 1KB，远离程序代码区
 *
 *  缓冲区 buf[12] 布局（每元素 4 字节，×100 精度）：
 *    [0]  = cruise_speed       (float, 0~5000)
 *    [1]  = aim_row            (float)
 *    [2]  = steer_deadzone     (float)
 *    [3]  = track_threshold    (float)
 *    [4]  = auto_run_timeout   (float)
 *    [5]  = pd_kp              (float)
 *    [6]  = pd_kd              (float)
 *    [7]  = pd_alpha           (float)
 *    [8]  = dev_lpf_alpha      (float)
 *    [9]  = version            (uint32)
 *    [10] = checksum           (uint32, 对 [0]~[8] 的 FNV-1a hash)
 *    [11] = magic              (uint32, 0xDEADBEEF 标记数据有效性)
 *
 *  版本号已升级；旧版转向和弯道参数不会按新布局读取。
 */

#include "flash.h"
#include "zf_common_headfile.h"
#include "config.h"

//=================================================== 存储参数 ===================================================
#define FLASH_SAVE_SECTOR    63    // 最后一个扇区
#define FLASH_SAVE_PAGE      3     // 该扇区最后一页
#define FLASH_BUF_SIZE       12    // 缓冲区元素个数
#define FLASH_MAGIC          0xDEADBEEF
#define FLASH_PARAM_VERSION  0x00040000  // v4: pd_max_out → dev_lpf_alpha

uint8 flash_params_valid = 0;

static flash_data_union buf[FLASH_BUF_SIZE];

static uint32 mc_param_checksum(void)
{
    uint32 hash = 2166136261u;
    for(uint8 i = 0; i < 9; i++)
    {
        hash ^= buf[i].uint32_type;
        hash *= 16777619u;
    }
    return hash;
}

static uint8 mc_param_values_valid(float speed, float aim_row, float deadzone,
                                    float track_th, float auto_run_time,
                                    float pd_kp, float pd_kd,
                                    float pd_alpha, float dev_lpf_alpha)
{
    if(speed != speed || aim_row != aim_row || deadzone != deadzone
        || track_th != track_th || auto_run_time != auto_run_time
        || pd_kp != pd_kp || pd_kd != pd_kd
        || pd_alpha != pd_alpha || dev_lpf_alpha != dev_lpf_alpha) return 0;
    if(speed < 0.0f || speed > 5500.0f) return 0;
    if(aim_row < 1.0f || aim_row > (float)MT9V03X_H) return 0;
    if(deadzone < 0.0f || deadzone > 20.0f) return 0;
    if(track_th < 0.0f || track_th > 255.0f) return 0;
    if(auto_run_time < 1.0f || auto_run_time > 120.0f) return 0;
    if(pd_kp < 0.0f || pd_kp > 1000.0f) return 0;
    if(pd_kd < 0.0f || pd_kd > 1000.0f) return 0;
    if(pd_alpha < 0.0f || pd_alpha > 1.0f) return 0;
    if(dev_lpf_alpha < 0.0f || dev_lpf_alpha > 1.0f) return 0;
    return 1;
}

//=================================================== API 实现 ===================================================

void mc_param_load_from_flash(void)
{
    if (flash_check(FLASH_SAVE_SECTOR, FLASH_SAVE_PAGE))
    {
        flash_read_page(FLASH_SAVE_SECTOR, FLASH_SAVE_PAGE, (uint32 *)buf, FLASH_BUF_SIZE);

        if (buf[11].uint32_type == FLASH_MAGIC
            && mc_param_values_valid(buf[0].float_type, buf[1].float_type,
                                     buf[2].float_type, buf[3].float_type,
                                     buf[4].float_type, buf[5].float_type,
                                     buf[6].float_type, buf[7].float_type,
                                     buf[8].float_type)
            && buf[9].uint32_type == FLASH_PARAM_VERSION
            && buf[10].uint32_type == mc_param_checksum())
        {
            flash_params_valid = 1;
            g_mc_cruise_speed      = (int16)buf[0].float_type;
            g_mc_aim_row           = (int16)buf[1].float_type;
            g_mc_steer_deadzone    = (int16)buf[2].float_type;
            g_mc_track_threshold   = (uint8)buf[3].float_type;
            g_mc_auto_run_timeout  = (int16)buf[4].float_type;
            g_camera_pd.fKp        = buf[5].float_type;
            g_camera_pd.fKd        = buf[6].float_type;
            g_camera_pd.alpha      = buf[7].float_type;
            g_mc_dev_lpf_alpha     = buf[8].float_type;
            return;
        }
    }
    flash_params_valid = 0;
}

void mc_param_save_to_flash(void)
{
    buf[0].float_type  = (float)g_mc_cruise_speed;
    buf[1].float_type  = (float)g_mc_aim_row;
    buf[2].float_type  = (float)g_mc_steer_deadzone;
    buf[3].float_type  = (float)g_mc_track_threshold;
    buf[4].float_type  = (float)g_mc_auto_run_timeout;
    buf[5].float_type  = g_camera_pd.fKp;
    buf[6].float_type  = g_camera_pd.fKd;
    buf[7].float_type  = g_camera_pd.alpha;
    buf[8].float_type  = g_mc_dev_lpf_alpha;
    buf[9].uint32_type = FLASH_PARAM_VERSION;
    buf[10].uint32_type = mc_param_checksum();
    buf[11].uint32_type = FLASH_MAGIC;

    flash_erase_sector(FLASH_SAVE_SECTOR, FLASH_SAVE_PAGE);
    flash_write_page(FLASH_SAVE_SECTOR, FLASH_SAVE_PAGE, (const uint32 *)buf, FLASH_BUF_SIZE);

    flash_params_valid = 1;
}
