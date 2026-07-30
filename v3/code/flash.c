/*
 * flash.c
 *
 *  Flash 运动控制参数存储模块实现
 *  存储位置：扇区63 页3（地址 0x0803FC00），共 1KB，远离程序代码区
 *
 *  缓冲区 buf[20] 布局（每元素 4 字节）：
 *    [0]  = straight_cruise    [1]  = curve_cruise
 *    [2]  = aim_row            [3]  = steer_deadzone
 *    [4]  = track_threshold    [5]  = auto_run_timeout
 *    [6]  = dev_lpf_alpha      [7]  = curve_threshold
 *    [8]  = gyro_kd
 *    [9]~[12]  = straight PD：Kp、Kd、Alpha、MaxOut
 *    [13]~[16] = curve PD：Kp、Kd、Alpha、MaxOut
 *    [17] = version            (uint32)
 *    [18] = checksum           (uint32，对 [0]~[16] 做 FNV-1a hash)
 *    [19] = magic              (uint32，0xDEADBEEF 标记数据有效性)
 *
 *  版本号已升级；旧版转向和弯道参数不会按新布局读取。
 */

#include "flash.h"
#include "zf_common_headfile.h"
#include "config.h"

//=================================================== 存储参数 ===================================================
#define FLASH_SAVE_SECTOR    63    // 最后一个扇区
#define FLASH_SAVE_PAGE      3     // 该扇区最后一页
#define FLASH_BUF_SIZE       20    // 17个参数 + 版本 + 校验 + 魔数
#define FLASH_MAGIC          0xDEADBEEF
#define FLASH_PARAM_VERSION  0x00050000  // v5: 直弯双PD + 双Cruise + CurveTH + GyroKd

uint8 flash_params_valid = 0;

static flash_data_union buf[FLASH_BUF_SIZE];

static uint32 mc_param_checksum(void)
{
    uint32 hash = 2166136261u;
    for(uint8 i = 0; i < 17; i++)
    {
        hash ^= buf[i].uint32_type;
        hash *= 16777619u;
    }
    return hash;
}

static uint8 mc_pd_values_valid(float kp, float kd, float alpha, float max_out)
{
    if(kp != kp || kd != kd || alpha != alpha || max_out != max_out) return 0;
    if(kp < 0.0f || kp > 500.0f) return 0;
    if(kd < 0.0f || kd > 500.0f) return 0;
    if(alpha < 0.0f || alpha > 1.0f) return 0;
    if(max_out < 0.0f || max_out > 10000.0f) return 0;
    return 1;
}

static uint8 mc_param_values_valid(void)
{
    float straight_speed = buf[0].float_type;
    float curve_speed = buf[1].float_type;
    float aim_row = buf[2].float_type;
    float deadzone = buf[3].float_type;
    float track_th = buf[4].float_type;
    float auto_run_time = buf[5].float_type;
    float dev_alpha = buf[6].float_type;
    float curve_th = buf[7].float_type;
    float gyro_kd = buf[8].float_type;

    if(straight_speed != straight_speed || curve_speed != curve_speed
        || aim_row != aim_row || deadzone != deadzone
        || track_th != track_th || auto_run_time != auto_run_time
        || dev_alpha != dev_alpha || curve_th != curve_th
        || gyro_kd != gyro_kd) return 0;
    if(straight_speed < 0.0f || straight_speed > 10000.0f) return 0;
    if(curve_speed < 0.0f || curve_speed > 10000.0f) return 0;
    if(aim_row < 1.0f || aim_row > (float)MT9V03X_H) return 0;
    if(deadzone < 0.0f || deadzone > 20.0f) return 0;
    if(track_th < 0.0f || track_th > 255.0f) return 0;
    if(auto_run_time < 1.0f || auto_run_time > 120.0f) return 0;
    if(dev_alpha < 0.0f || dev_alpha > 1.0f) return 0;
    if(curve_th < 0.0f || curve_th > 5.0f) return 0;
    if(gyro_kd < 0.0f || gyro_kd > 30.0f) return 0;
    if(!mc_pd_values_valid(buf[9].float_type, buf[10].float_type,
                           buf[11].float_type, buf[12].float_type)) return 0;
    if(!mc_pd_values_valid(buf[13].float_type, buf[14].float_type,
                           buf[15].float_type, buf[16].float_type)) return 0;
    return 1;
}

//=================================================== API 实现 ===================================================

void mc_param_load_from_flash(void)
{
    if (flash_check(FLASH_SAVE_SECTOR, FLASH_SAVE_PAGE))
    {
        flash_read_page(FLASH_SAVE_SECTOR, FLASH_SAVE_PAGE, (uint32 *)buf, FLASH_BUF_SIZE);

        if (buf[19].uint32_type == FLASH_MAGIC
            && mc_param_values_valid()
            && buf[17].uint32_type == FLASH_PARAM_VERSION
            && buf[18].uint32_type == mc_param_checksum())
        {
            flash_params_valid = 1;
            g_mc_straight_cruise_speed = (int16)buf[0].float_type;
            g_mc_curve_cruise_speed    = (int16)buf[1].float_type;
            g_mc_aim_row               = (int16)buf[2].float_type;
            g_mc_steer_deadzone        = (int16)buf[3].float_type;
            g_mc_track_threshold       = (uint8)buf[4].float_type;
            g_mc_auto_run_timeout      = (int16)buf[5].float_type;
            g_mc_dev_lpf_alpha         = buf[6].float_type;
            g_mc_curve_threshold       = buf[7].float_type;
            g_mc_gyro_kd               = (int16)buf[8].float_type;
            g_straight_pd.fKp          = buf[9].float_type;
            g_straight_pd.fKd          = buf[10].float_type;
            g_straight_pd.alpha        = buf[11].float_type;
            g_straight_pd.fMax_Out     = buf[12].float_type;
            g_curve_pd.fKp             = buf[13].float_type;
            g_curve_pd.fKd             = buf[14].float_type;
            g_curve_pd.alpha           = buf[15].float_type;
            g_curve_pd.fMax_Out        = buf[16].float_type;
            return;
        }
    }
    flash_params_valid = 0;
}

void mc_param_save_to_flash(void)
{
    buf[0].float_type   = (float)g_mc_straight_cruise_speed;
    buf[1].float_type   = (float)g_mc_curve_cruise_speed;
    buf[2].float_type   = (float)g_mc_aim_row;
    buf[3].float_type   = (float)g_mc_steer_deadzone;
    buf[4].float_type   = (float)g_mc_track_threshold;
    buf[5].float_type   = (float)g_mc_auto_run_timeout;
    buf[6].float_type   = g_mc_dev_lpf_alpha;
    buf[7].float_type   = g_mc_curve_threshold;
    buf[8].float_type   = (float)g_mc_gyro_kd;
    buf[9].float_type   = g_straight_pd.fKp;
    buf[10].float_type  = g_straight_pd.fKd;
    buf[11].float_type  = g_straight_pd.alpha;
    buf[12].float_type  = g_straight_pd.fMax_Out;
    buf[13].float_type  = g_curve_pd.fKp;
    buf[14].float_type  = g_curve_pd.fKd;
    buf[15].float_type  = g_curve_pd.alpha;
    buf[16].float_type  = g_curve_pd.fMax_Out;
    buf[17].uint32_type = FLASH_PARAM_VERSION;
    buf[18].uint32_type = mc_param_checksum();
    buf[19].uint32_type = FLASH_MAGIC;

    flash_erase_sector(FLASH_SAVE_SECTOR, FLASH_SAVE_PAGE);
    flash_write_page(FLASH_SAVE_SECTOR, FLASH_SAVE_PAGE, (const uint32 *)buf, FLASH_BUF_SIZE);

    flash_params_valid = 1;
}
