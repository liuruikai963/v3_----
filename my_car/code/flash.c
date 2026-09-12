/*
 * flash.c
 *
 *  Flash 运动控制参数存储模块实现
 *  存储位置：扇区63 页3（地址 0x0803FC00），共 1KB，远离程序代码区
 *
 *  缓冲区 buf[48] 布局（每元素 4 字节）：
 *    [0]  = straight_cruise    [1]  = curve_cruise
 *    [2]  = short_cruise       [3]  = aim_row
 *    [4]  = steer_deadzone     [5]  = track_threshold
 *    [6]  = auto_run_timeout   [7]  = dev_lpf_alpha
 *    [8]  = short_threshold    [9]  = curve_threshold
 *    [10] = gyro_kd            [23] = reserved（内轮反转限幅已删除，槽位保留）
 *    [11]~[14] = straight steering PID：Kp、Kd、MaxOut（[13]保留为旧布局占位）
 *    [15]~[18] = short steering PID：Kp、Kd、MaxOut（[17]保留为旧布局占位）
 *    [19]~[22] = curve steering PID：Kp、Kd、MaxOut（[21]保留为旧布局占位）
 *    [24] = brake_cruise_speed
 *    [25]~[28] = brake steering PID：Kp、Kd、MaxOut（[27]保留为旧布局占位）
 *    [29] = s_curve_cruise_speed
 *    [30]~[33] = s_curve steering PID：Kp、Kd、MaxOut（[32]保留为旧布局占位）
 *    [34] = long_straight_cruise_speed
 *    [35]~[38] = long steering PID：Kp、Kd、MaxOut（[37]保留为旧布局占位）
 *    [39] = launch_speed
 *    [40] = launch_seconds
 *    [41] = no_s_start         (S弯可用窗口开始时刻，秒)
 *    [42] = no_s_end           (S弯可用窗口结束时刻，秒)
 *    [43] = force_curve_start  (强制弯道区间开始时刻，秒)
 *    [44] = force_curve_end    (强制弯道区间结束时刻，秒)
 *    [45] = roundabout_cruise_speed (环岛巡航速度，float)
 *    [46] = force_curve_cruise_speed (强制弯道巡航速度，float)
 *    [47] = otsu_min           (大津法阈值下限，float)
 *    [48]~[51] = 常规速度 PI：Kp、Ki、MaxIout、MaxOut
 *    [52]~[55] = 弯道专属速度 PI：Kp、Ki、MaxIout、MaxOut
 *    [56]~[59] = 起步低速区速度 PI：Kp、Ki、MaxIout、MaxOut
 *    [60]~[63] = 环岛转向 PID：Kp、Kd、reserved、MaxOut
 *    [64]~[67] = 环岛专属速度 PI：Kp、Ki、MaxIout、MaxOut
 *    [68] = otsu_max           (大津法阈值上限，float)
 *    [69] = version            (uint32)
 *    [70] = checksum           (uint32，对 [0]~[68] 做 FNV-1a hash)
 *    [71] = magic              (uint32，0xDEADBEEF 标记数据有效性)
 *
 *  版本号已升级；旧版参数不会按新布局读取。
 */

#include "flash.h"
#include "zf_common_headfile.h"
#include "config.h"
#include "roundabout.h"

//=================================================== 存储参数 ===================================================
#define FLASH_SAVE_SECTOR    63    // 最后一个扇区
#define FLASH_SAVE_PAGE      3     // 该扇区最后一页
#define FLASH_BUF_SIZE       72    // 69个参数 + 版本 + 校验 + 魔数
#define FLASH_MAGIC          0xDEADBEEF
#define FLASH_PARAM_VERSION  0x00190000  // v25: 增加大津法上下限 otsu_min / otsu_max

uint8 flash_params_valid = 0;

static flash_data_union buf[FLASH_BUF_SIZE];

static uint32 mc_param_checksum(void)
{
    uint32 hash = 2166136261u;
    for(uint8 i = 0; i < 69; i++)
    {
        hash ^= buf[i].uint32_type;
        hash *= 16777619u;
    }
    return hash;
}

static uint8 mc_pd_values_valid(float kp, float kd, float max_out)
{
    if(kp != kp || kd != kd || max_out != max_out) return 0;
    if(kp < 0.0f || kp > 500.0f) return 0;
    if(kd < 0.0f || kd > 500.0f) return 0;
    if(max_out < 0.0f || max_out > 10000.0f) return 0;
    return 1;
}

static uint8 mc_pid_values_valid(float kp, float ki, float max_iout, float max_out)
{
    if(kp != kp || ki != ki || max_iout != max_iout || max_out != max_out) return 0;
    if(kp < 0.0f || kp > 500.0f) return 0;
    if(ki < 0.0f || ki > 500.0f) return 0;
    if(max_iout < 0.0f || max_iout > 10000.0f) return 0;
    if(max_out < 0.0f || max_out > 10000.0f) return 0;
    return 1;
}

static uint8 mc_param_values_valid(void)
{
    float straight_speed = buf[0].float_type;
    float curve_speed    = buf[1].float_type;
    float short_speed    = buf[2].float_type;
    float aim_row        = buf[3].float_type;
    float deadzone       = buf[4].float_type;
    float track_th       = buf[5].float_type;
    float auto_run_time  = buf[6].float_type;
    float dev_alpha      = buf[7].float_type;
    float short_th       = buf[8].float_type;
    float curve_th       = buf[9].float_type;
    float gyro_kd        = buf[10].float_type;
    float brake_speed    = buf[24].float_type;
    float s_curve_speed  = buf[29].float_type;
    float long_speed     = buf[34].float_type;
    float launch_speed   = buf[39].float_type;
    float roundabout_speed = buf[45].float_type;
    float left_kp        = buf[48].float_type;
    float left_ki        = buf[49].float_type;
    float left_max_iout  = buf[50].float_type;
    float left_max_out   = buf[51].float_type;
    float right_kp       = buf[52].float_type;
    float right_ki       = buf[53].float_type;
    float right_max_iout = buf[54].float_type;
    float right_max_out  = buf[55].float_type;
    float launch_kp       = buf[56].float_type;
    float launch_ki       = buf[57].float_type;
    float launch_max_iout = buf[58].float_type;
    float launch_max_out  = buf[59].float_type;

    if(straight_speed != straight_speed || curve_speed != curve_speed
        || short_speed != short_speed || aim_row != aim_row
        || deadzone != deadzone || track_th != track_th
        || auto_run_time != auto_run_time || dev_alpha != dev_alpha
        || short_th != short_th || curve_th != curve_th
        || gyro_kd != gyro_kd
        || brake_speed != brake_speed || s_curve_speed != s_curve_speed
        || long_speed != long_speed || launch_speed != launch_speed
        || roundabout_speed != roundabout_speed) return 0;
    if(straight_speed < -3000.0f || straight_speed > 10000.0f) return 0;
    if(curve_speed < -3000.0f || curve_speed > 10000.0f) return 0;
    if(roundabout_speed < -3000.0f || roundabout_speed > 10000.0f) return 0;
    if(short_speed < -3000.0f || short_speed > 10000.0f) return 0;
    if(brake_speed < -6000.0f || brake_speed > 10000.0f) return 0;
    if(s_curve_speed < -3000.0f || s_curve_speed > 10000.0f) return 0;
    if(long_speed < -3000.0f || long_speed > 10000.0f) return 0;
    if(launch_speed < -6000.0f || launch_speed > 10000.0f) return 0;
    if(aim_row < 1.0f || aim_row > (float)MT9V03X_H) return 0;
    if(deadzone < 0.0f || deadzone > 20.0f) return 0;
    if(track_th < 0.0f || track_th > 255.0f) return 0;
    if(auto_run_time < 1.0f || auto_run_time > 120.0f) return 0;
    if(dev_alpha < 0.0f || dev_alpha > 1.0f) return 0;
    if(short_th < 0.0f || short_th > 5.0f) return 0;
    if(curve_th < 0.0f || curve_th > 5.0f) return 0;
    if(gyro_kd < 0.0f || gyro_kd > 30.0f) return 0;
    if(!mc_pd_values_valid(buf[11].float_type, buf[12].float_type, buf[14].float_type)) return 0;
    if(!mc_pd_values_valid(buf[15].float_type, buf[16].float_type, buf[18].float_type)) return 0;
    if(!mc_pd_values_valid(buf[19].float_type, buf[20].float_type, buf[22].float_type)) return 0;
    if(!mc_pd_values_valid(buf[25].float_type, buf[26].float_type, buf[28].float_type)) return 0;
    if(!mc_pd_values_valid(buf[30].float_type, buf[31].float_type, buf[33].float_type)) return 0;
    if(!mc_pd_values_valid(buf[35].float_type, buf[36].float_type, buf[38].float_type)) return 0;
    if(buf[40].float_type < 0.0f || buf[40].float_type > 5.0f) return 0;
    if(!mc_pid_values_valid(left_kp, left_ki, left_max_iout, left_max_out)) return 0;
    if(!mc_pid_values_valid(right_kp, right_ki, right_max_iout, right_max_out)) return 0;
    if(!mc_pid_values_valid(launch_kp, launch_ki, launch_max_iout, launch_max_out)) return 0;
    if(!mc_pd_values_valid(buf[60].float_type, buf[61].float_type, buf[63].float_type)) return 0;
    if(!mc_pid_values_valid(buf[64].float_type, buf[65].float_type, buf[66].float_type, buf[67].float_type)) return 0;
    if(buf[41].float_type < 0.0f || buf[41].float_type > 25.0f) return 0;
    if(buf[42].float_type < 0.0f || buf[42].float_type > 25.0f) return 0;
    if(buf[43].float_type < 0.0f || buf[43].float_type > 25.0f) return 0;
    if(buf[44].float_type < 0.0f || buf[44].float_type > 25.0f) return 0;
    float otsu_min = buf[47].float_type;
    float otsu_max = buf[68].float_type;
    if(otsu_min != otsu_min || otsu_max != otsu_max) return 0;
    if(otsu_min < 0.0f || otsu_min > 255.0f) return 0;
    if(otsu_max < 0.0f || otsu_max > 255.0f) return 0;
    if(otsu_min > otsu_max) return 0;
    return 1;
}

//=================================================== API 实现 ===================================================

void mc_param_load_from_flash(void)
{
    if (flash_check(FLASH_SAVE_SECTOR, FLASH_SAVE_PAGE))
    {
        flash_read_page(FLASH_SAVE_SECTOR, FLASH_SAVE_PAGE, (uint32 *)buf, FLASH_BUF_SIZE);

        if (buf[71].uint32_type == FLASH_MAGIC
            && mc_param_values_valid()
            && buf[69].uint32_type == FLASH_PARAM_VERSION
            && buf[70].uint32_type == mc_param_checksum())
        {
            flash_params_valid = 1;
            g_mc_straight_cruise_speed = (int16)buf[0].float_type;
            g_mc_curve_cruise_speed    = (int16)buf[1].float_type;
            g_mc_short_cruise_speed    = (int16)buf[2].float_type;
            g_mc_aim_row               = (int16)buf[3].float_type;
            g_mc_steer_deadzone        = (int16)buf[4].float_type;
            g_mc_track_threshold       = (uint8)buf[5].float_type;
            g_mc_auto_run_timeout      = (int16)buf[6].float_type;
            g_mc_dev_lpf_alpha         = buf[7].float_type;
            g_mc_short_row_threshold   = (int16)buf[8].float_type;
            g_mc_curve_row_threshold   = (int16)buf[9].float_type;
            g_mc_gyro_kd               = (int16)buf[10].float_type;
            g_mc_brake_cruise_speed    = (int16)buf[24].float_type;
            g_mc_s_curve_cruise_speed  = (int16)buf[29].float_type;
            g_mc_long_straight_cruise_speed = (int16)buf[34].float_type;
            g_mc_launch_speed = (int16)buf[39].float_type;
            g_mc_launch_seconds = buf[40].float_type;
            g_mc_no_s_start = buf[41].float_type;
            g_mc_no_s_end = buf[42].float_type;
            g_mc_force_curve_start = buf[43].float_type;
            g_mc_force_curve_end = buf[44].float_type;
            g_mc_roundabout_cruise_speed = (int16)buf[45].float_type;
            g_mc_force_curve_cruise_speed = (int16)buf[46].float_type;
            g_mc_otsu_min              = (uint8)buf[47].float_type;
            g_mc_otsu_max              = (uint8)buf[68].float_type;
            g_speed_pid.fKp       = buf[48].float_type;
            g_speed_pid.fKi       = buf[49].float_type;
            g_speed_pid.fMax_Iout = buf[50].float_type;
            g_speed_pid.fMax_Out  = buf[51].float_type;
            g_curve_speed_pid.fKp       = buf[52].float_type;
            g_curve_speed_pid.fKi       = buf[53].float_type;
            g_curve_speed_pid.fMax_Iout = buf[54].float_type;
            g_curve_speed_pid.fMax_Out  = buf[55].float_type;
            g_launch_speed_pid.fKp       = buf[56].float_type;
            g_launch_speed_pid.fKi       = buf[57].float_type;
            g_launch_speed_pid.fMax_Iout = buf[58].float_type;
            g_launch_speed_pid.fMax_Out  = buf[59].float_type;
            g_straight_steer_pid.fKp          = buf[11].float_type;
            g_straight_steer_pid.fKd          = buf[12].float_type;
            g_straight_steer_pid.fMax_Out     = buf[14].float_type;
            g_short_steer_pid.fKp             = buf[15].float_type;
            g_short_steer_pid.fKd             = buf[16].float_type;
            g_short_steer_pid.fMax_Out        = buf[18].float_type;
            g_curve_steer_pid.fKp             = buf[19].float_type;
            g_curve_steer_pid.fKd             = buf[20].float_type;
            g_curve_steer_pid.fMax_Out        = buf[22].float_type;
            g_brake_steer_pid.fKp             = buf[25].float_type;
            g_brake_steer_pid.fKd             = buf[26].float_type;
            g_brake_steer_pid.fMax_Out        = buf[28].float_type;
            if (buf[30].float_type >= 10.0f && buf[30].float_type <= 70.0f)
            {
                g_roundabout_state3_min_y     = (int16)buf[30].float_type;
            }
            if (buf[31].float_type >= 10.0f && buf[31].float_type <= 70.0f)
            {
                g_roundabout_state3_max_y     = (int16)buf[31].float_type;
            }
            // g_s_curve_steer_pid.fMax_Out      = buf[33].float_type;
            g_long_steer_pid.fKp              = buf[35].float_type;
            g_long_steer_pid.fKd              = buf[36].float_type;
            g_long_steer_pid.fMax_Out         = buf[38].float_type;
            g_roundabout_steer_pid.fKp        = buf[60].float_type;
            g_roundabout_steer_pid.fKd        = buf[61].float_type;
            g_roundabout_steer_pid.fMax_Out   = buf[63].float_type;
            g_roundabout_speed_pid.fKp        = buf[64].float_type;
            g_roundabout_speed_pid.fKi        = buf[65].float_type;
            g_roundabout_speed_pid.fMax_Iout  = buf[66].float_type;
            g_roundabout_speed_pid.fMax_Out   = buf[67].float_type;
            return;
        }
    }
    flash_params_valid = 0;
}

void mc_param_save_to_flash(void)
{
    buf[0].float_type   = (float)g_mc_straight_cruise_speed;
    buf[1].float_type   = (float)g_mc_curve_cruise_speed;
    buf[2].float_type   = (float)g_mc_short_cruise_speed;
    buf[3].float_type   = (float)g_mc_aim_row;
    buf[4].float_type   = (float)g_mc_steer_deadzone;
    buf[5].float_type   = (float)g_mc_track_threshold;
    buf[6].float_type   = (float)g_mc_auto_run_timeout;
    buf[7].float_type   = g_mc_dev_lpf_alpha;
    buf[8].float_type   = (float)g_mc_short_row_threshold;
    buf[9].float_type   = (float)g_mc_curve_row_threshold;
    buf[10].float_type  = (float)g_mc_gyro_kd;
    buf[23].float_type  = 0.0f;  // 内轮反转限幅已删除，槽位保留
    buf[24].float_type  = (float)g_mc_brake_cruise_speed;
    buf[29].float_type  = (float)g_mc_s_curve_cruise_speed;
    buf[32].uint32_type  = 0u;
    buf[37].uint32_type  = 0u;
    buf[11].float_type  = g_straight_steer_pid.fKp;
    buf[12].float_type  = g_straight_steer_pid.fKd;
    buf[14].float_type  = g_straight_steer_pid.fMax_Out;
    buf[15].float_type  = g_short_steer_pid.fKp;
    buf[16].float_type  = g_short_steer_pid.fKd;
    buf[18].float_type  = g_short_steer_pid.fMax_Out;
    buf[19].float_type  = g_curve_steer_pid.fKp;
    buf[20].float_type  = g_curve_steer_pid.fKd;
    buf[22].float_type  = g_curve_steer_pid.fMax_Out;
    buf[25].float_type  = g_brake_steer_pid.fKp;
    buf[26].float_type  = g_brake_steer_pid.fKd;
    buf[28].float_type  = g_brake_steer_pid.fMax_Out;
    buf[30].float_type  = (float)g_roundabout_state3_min_y;
    buf[31].float_type  = (float)g_roundabout_state3_max_y;
    buf[33].float_type  = 0.0f;
    buf[34].float_type  = (float)g_mc_long_straight_cruise_speed;
    buf[35].float_type  = g_long_steer_pid.fKp;
    buf[36].float_type  = g_long_steer_pid.fKd;
    buf[38].float_type  = g_long_steer_pid.fMax_Out;
    buf[39].float_type  = (float)g_mc_launch_speed;
    buf[40].float_type  = g_mc_launch_seconds;
    buf[41].float_type  = g_mc_no_s_start;
    buf[42].float_type  = g_mc_no_s_end;
    buf[43].float_type  = g_mc_force_curve_start;
    buf[44].float_type  = g_mc_force_curve_end;
    buf[45].float_type  = (float)g_mc_roundabout_cruise_speed;
    buf[46].float_type  = (float)g_mc_force_curve_cruise_speed;
    buf[47].float_type  = (float)g_mc_otsu_min;
    buf[48].float_type  = g_speed_pid.fKp;
    buf[49].float_type  = g_speed_pid.fKi;
    buf[50].float_type  = g_speed_pid.fMax_Iout;
    buf[51].float_type  = g_speed_pid.fMax_Out;
    buf[52].float_type  = g_curve_speed_pid.fKp;
    buf[53].float_type  = g_curve_speed_pid.fKi;
    buf[54].float_type  = g_curve_speed_pid.fMax_Iout;
    buf[55].float_type  = g_curve_speed_pid.fMax_Out;
    buf[56].float_type  = g_launch_speed_pid.fKp;
    buf[57].float_type  = g_launch_speed_pid.fKi;
    buf[58].float_type  = g_launch_speed_pid.fMax_Iout;
    buf[59].float_type  = g_launch_speed_pid.fMax_Out;
    buf[60].float_type  = g_roundabout_steer_pid.fKp;
    buf[61].float_type  = g_roundabout_steer_pid.fKd;
    buf[62].uint32_type = 0u;
    buf[63].float_type  = g_roundabout_steer_pid.fMax_Out;
    buf[64].float_type  = g_roundabout_speed_pid.fKp;
    buf[65].float_type  = g_roundabout_speed_pid.fKi;
    buf[66].float_type  = g_roundabout_speed_pid.fMax_Iout;
    buf[67].float_type  = g_roundabout_speed_pid.fMax_Out;
    buf[68].float_type  = (float)g_mc_otsu_max;
    buf[69].uint32_type = FLASH_PARAM_VERSION;
    buf[70].uint32_type = mc_param_checksum();
    buf[71].uint32_type = FLASH_MAGIC;

    flash_erase_sector(FLASH_SAVE_SECTOR, FLASH_SAVE_PAGE);
    flash_write_page(FLASH_SAVE_SECTOR, FLASH_SAVE_PAGE, (const uint32 *)buf, FLASH_BUF_SIZE);

    flash_params_valid = 1;
}
