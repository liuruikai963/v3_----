/*
 * Author: LiuRuiKai
 * Date: 2026-07-07
 *
 * my_menu_demo.c
 *
 *  菜单页面定义与 Auto Run 发车前摄像头预览
 */

#include "my_menu_demo.h"
#include "config.h"
#include "my_sd_card.h"
#include "Motion Control.h"
#include "motor.h"
#include "flash.h"
#include "sd_record.h"
#include "roundabout.h"

#include "zf_driver_soft_iic.h"
#include "zf_device_config.h"

#include <string.h>
#include <stdio.h>

#define SD_PROFILE_MAGIC    0x4D435052u  // "MCPR"：运动控制参数记录
#define SD_PROFILE_VERSION  0x000Eu      // v14: 新增大津法上下限 otsu_min / otsu_max，旧版存档（v13）不再载入
#define SD_PROFILE_HEADER_SIZE 12u
#define SD_PROFILE_STABLE_OFFSET 2u      // 稳定版使用倒数第2扇区
#define SD_PROFILE_FAST_OFFSET   3u      // 快速版使用倒数第3扇区
#define SD_PROFILE_OTHER_OFFSET  4u      // 其他版使用倒数第4扇区
#define SD_PROFILE_MAX_OFFSET    5u      // 极致版使用倒数第5扇区
#define SD_PROFILE_UART_BAUD     460800u // 参数串口发送波特率（与回放一致），上位机按此接收
// 电机测试默认目标转速（5ms编码器计数差，与巡航速度同单位）
#define MOTOR_TEST_SPEED_DEFAULT  300
#define MOTOR_TEST_SPEED_MIN      0
#define MOTOR_TEST_SPEED_MAX      2000
#define MOTOR_TEST_SPEED_STEP     50

typedef enum
{
    SD_PROFILE_STABLE = 0,
    SD_PROFILE_FAST,
    SD_PROFILE_OTHER,
    SD_PROFILE_MAX
} SDProfileSlot;

// 保存所有影响巡线结果的运行参数。即使某个参数暂时未在OLED显示，也一并保存，
// 避免加载后出现“屏幕数值相同，但实际控制效果不同”。
typedef struct
{
    int16 straight_cruise;
    int16 curve_cruise;
    int16 short_cruise;
    int16 brake_cruise;      // 大减速巡航速度（长直道后进减速区使用）
    int16 aim_row;
    int16 steer_deadzone;
    int16 auto_run_timeout;
    int16 gyro_kd;
    uint8 track_threshold;
    uint8 otsu_min;
    uint8 otsu_max;
    uint8 reserved;
    float dev_lpf_alpha;
    float short_threshold;
    float curve_threshold;
    float straight_kp;
    float straight_kd;
    float straight_max_out;
    float short_kp;
    float short_kd;
    float short_max_out;
    float curve_kp;
    float curve_kd;
    float curve_max_out;
    float brake_kp;
    float brake_kd;
    float brake_max_out;
    int16 s_curve_cruise;    // S弯道巡航速度（默认复用弯道，可独立调节）
    float s_curve_kp;
    float s_curve_kd;
    float s_curve_max_out;
    int16 long_straight_cruise;  // 长直道巡航速度（默认复用直道，可独立调节）
    float long_kp;
    float long_kd;
    float long_max_out;
    int16 launch_speed;          // 起步加速速度（期间转向用直道PD）
    float launch_seconds;
    float left_speed_kp;
    float left_speed_ki;
    float left_speed_max_iout;
    float left_speed_max_out;
    float right_speed_kp;
    float right_speed_ki;
    float right_speed_max_iout;
    float right_speed_max_out;
    float launch_speed_kp;       // 起步低速区（0~150）速度PI：Kp
    float launch_speed_ki;       // 起步低速区速度PI：Ki
    float launch_speed_max_iout; // 起步低速区速度PI：积分限幅
    float launch_speed_max_out;  // 起步低速区速度PI：输出限幅
    float no_s_start;          // S弯道可用窗口开始时刻（秒，含发车等待1s）
    float no_s_end;            // S弯道可用窗口结束时刻（秒）；start=0且end=0关闭S弯识别
    float force_curve_start;   // 强制弯道区间开始时刻（秒，0,0=关闭）
    float force_curve_end;     // 强制弯道区间结束时刻（秒），区间内全按弯道处理
    int16 force_curve_cruise;  // 强制弯道专属巡航速度
    int16 roundabout_cruise;   // 环岛巡航速度（默认与弯道一致，可独立调节）
    float roundabout_kp;       // 环岛转向 Kp
    float roundabout_kd;       // 环岛转向 Kd
    float roundabout_max_out;  // 环岛转向最大输出
    float roundabout_speed_kp; // 环岛速度 Kp
    float roundabout_speed_ki; // 环岛速度 Ki
    float roundabout_speed_max_iout; // 环岛速度最大积分
    float roundabout_speed_max_out;  // 环岛速度最大输出
} SDProfilePayload;

_Static_assert(SD_PROFILE_HEADER_SIZE + sizeof(SDProfilePayload) <= SD_BLOCK_SIZE,
               "SD profile record exceeds one sector");

// ======================== 菜单页面定义 ========================
struct page main_page    = {0};
struct page speed_page   = {0};
struct page drive_tune_page = {0};
struct page straight_tune_page = {0};
struct page long_straight_tune_page = {0};
struct page short_tune_page = {0};
struct page curve_tune_page = {0};
struct page brake_tune_page = {0};
struct page roundabout_tune_page = {0};
struct page s_curve_tune_page = {0};
struct page speed_pid_page = {0};
struct page curve_speed_pid_page = {0};
struct page roundabout_speed_pid_page = {0};
struct page launch_speed_pid_page = {0};
struct page data_page    = {0};
struct page auto_run_page = {0};
struct page sd_card_page = {0};
struct page sd_stable_page = {0};
struct page sd_fast_page = {0};
struct page sd_other_page = {0};
struct page sd_max_page = {0};
struct page record_run_page = {0};

// ======================== SD 卡保存变量 ========================
int16 g_auto_run_switch = 0;
int16 g_record_run_switch = 0;
static uint8 demo_sd_buf[SD_BLOCK_SIZE];

// ======================== SD 卡参数版本 ========================

static uint32 sd_profile_crc32(const uint8 *data, uint16 length)
{
    uint32 crc = 0xFFFFFFFFu;
    uint16 i;
    uint8 bit;

    for(i = 0; i < length; i++)
    {
        crc ^= data[i];
        for(bit = 0; bit < 8; bit++)
            crc = (crc >> 1) ^ ((crc & 1u) ? 0xEDB88320u : 0u);
    }
    return ~crc;
}

static uint8 sd_profile_float_valid(float value, float min_value, float max_value)
{
    if(value != value) return 0;                                                // 拒绝 NaN
    return (value >= min_value && value <= max_value) ? 1 : 0;
}

static uint8 sd_profile_payload_valid(const SDProfilePayload *p)
{
    if(p == NULL) return 0;
    if(p->straight_cruise < -3000 || p->straight_cruise > 10000) return 0;
    if(p->curve_cruise < -3000 || p->curve_cruise > 10000) return 0;
    if(p->short_cruise < -3000 || p->short_cruise > 10000) return 0;
    if(p->brake_cruise < -6000 || p->brake_cruise > 10000) return 0;
    if(p->aim_row < 1 || p->aim_row > MC_IMAGE_H) return 0;
    if(p->steer_deadzone < 0 || p->steer_deadzone > 20) return 0;
    if(p->auto_run_timeout < 1 || p->auto_run_timeout > 120) return 0;
    if(p->gyro_kd < 0 || p->gyro_kd > 30) return 0;
    if(p->otsu_min > p->otsu_max) return 0;
    if(!sd_profile_float_valid(p->dev_lpf_alpha, 0.0f, 1.0f)) return 0;
    if(!sd_profile_float_valid(p->short_threshold, 0.0f, 69.0f)) return 0;
    if(!sd_profile_float_valid(p->curve_threshold, 0.0f, 69.0f)) return 0;

    if(!sd_profile_float_valid(p->straight_kp, 0.0f, 500.0f)
       || !sd_profile_float_valid(p->straight_kd, 0.0f, 500.0f)
       || !sd_profile_float_valid(p->straight_max_out, 0.0f, 10000.0f)) return 0;
    if(!sd_profile_float_valid(p->short_kp, 0.0f, 500.0f)
       || !sd_profile_float_valid(p->short_kd, 0.0f, 500.0f)
       || !sd_profile_float_valid(p->short_max_out, 0.0f, 10000.0f)) return 0;
    if(!sd_profile_float_valid(p->curve_kp, 0.0f, 500.0f)
       || !sd_profile_float_valid(p->curve_kd, 0.0f, 500.0f)
       || !sd_profile_float_valid(p->curve_max_out, 0.0f, 10000.0f)) return 0;
    if(!sd_profile_float_valid(p->brake_kp, 0.0f, 500.0f)
       || !sd_profile_float_valid(p->brake_kd, 0.0f, 500.0f)
       || !sd_profile_float_valid(p->brake_max_out, 0.0f, 10000.0f)) return 0;
    if(p->s_curve_cruise < -3000 || p->s_curve_cruise > 10000) return 0;
    if(!sd_profile_float_valid(p->s_curve_kp, 0.0f, 500.0f)
       || !sd_profile_float_valid(p->s_curve_kd, 0.0f, 500.0f)
       || !sd_profile_float_valid(p->s_curve_max_out, 0.0f, 10000.0f)) return 0;
    if(p->long_straight_cruise < -3000 || p->long_straight_cruise > 10000) return 0;
    if(!sd_profile_float_valid(p->long_kp, 0.0f, 500.0f)
       || !sd_profile_float_valid(p->long_kd, 0.0f, 500.0f)
       || !sd_profile_float_valid(p->long_max_out, 0.0f, 10000.0f)) return 0;
    if(p->launch_speed < -6000 || p->launch_speed > 10000) return 0;
    if(!sd_profile_float_valid(p->launch_seconds, 0.0f, 5.0f)) return 0;
    if(!sd_profile_float_valid(p->left_speed_kp, 0.0f, 500.0f)
       || !sd_profile_float_valid(p->left_speed_ki, 0.0f, 500.0f)
       || !sd_profile_float_valid(p->left_speed_max_iout, 0.0f, 10000.0f)
       || !sd_profile_float_valid(p->left_speed_max_out, 0.0f, 10000.0f)) return 0;
    if(!sd_profile_float_valid(p->right_speed_kp, 0.0f, 500.0f)
       || !sd_profile_float_valid(p->right_speed_ki, 0.0f, 500.0f)
       || !sd_profile_float_valid(p->right_speed_max_iout, 0.0f, 10000.0f)
       || !sd_profile_float_valid(p->right_speed_max_out, 0.0f, 10000.0f)) return 0;
    if(!sd_profile_float_valid(p->launch_speed_kp, 0.0f, 500.0f)
       || !sd_profile_float_valid(p->launch_speed_ki, 0.0f, 500.0f)
       || !sd_profile_float_valid(p->launch_speed_max_iout, 0.0f, 10000.0f)
       || !sd_profile_float_valid(p->launch_speed_max_out, 0.0f, 10000.0f)) return 0;
    if(!sd_profile_float_valid(p->no_s_start, 0.0f, 25.0f)) return 0;
    if(!sd_profile_float_valid(p->no_s_end, 0.0f, 25.0f)) return 0;
    if(!sd_profile_float_valid(p->force_curve_start, 0.0f, 25.0f)) return 0;
    if(!sd_profile_float_valid(p->force_curve_end, 0.0f, 25.0f)) return 0;
    if(p->force_curve_cruise < -3000 || p->force_curve_cruise > 10000) return 0;
    if(p->roundabout_cruise < -3000 || p->roundabout_cruise > 10000) return 0;
    if(!sd_profile_float_valid(p->roundabout_kp, 0.0f, 500.0f)
       || !sd_profile_float_valid(p->roundabout_kd, 0.0f, 500.0f)
       || !sd_profile_float_valid(p->roundabout_max_out, 0.0f, 10000.0f)) return 0;
    if(!sd_profile_float_valid(p->roundabout_speed_kp, 0.0f, 500.0f)
       || !sd_profile_float_valid(p->roundabout_speed_ki, 0.0f, 500.0f)
       || !sd_profile_float_valid(p->roundabout_speed_max_iout, 0.0f, 10000.0f)
       || !sd_profile_float_valid(p->roundabout_speed_max_out, 0.0f, 10000.0f)) return 0;
    return 1;
}

static void sd_profile_capture(SDProfilePayload *p)
{
    memset(p, 0, sizeof(*p));
    p->straight_cruise = g_mc_straight_cruise_speed;
    p->curve_cruise = g_mc_curve_cruise_speed;
    p->short_cruise = g_mc_short_cruise_speed;
    p->brake_cruise = g_mc_brake_cruise_speed;
    p->aim_row = g_mc_aim_row;
    p->steer_deadzone = g_mc_steer_deadzone;
    p->auto_run_timeout = g_mc_auto_run_timeout;
    p->gyro_kd = g_mc_gyro_kd;
    p->track_threshold = g_mc_track_threshold;
    p->otsu_min = g_mc_otsu_min;
    p->otsu_max = g_mc_otsu_max;
    p->dev_lpf_alpha = g_mc_dev_lpf_alpha;
    p->short_threshold = (float)g_mc_short_row_threshold;
    p->curve_threshold = (float)g_mc_curve_row_threshold;
    p->straight_kp = g_straight_steer_pid.fKp;
    p->straight_kd = g_straight_steer_pid.fKd;
    p->straight_max_out = g_straight_steer_pid.fMax_Out;
    p->short_kp = g_short_steer_pid.fKp;
    p->short_kd = g_short_steer_pid.fKd;
    p->short_max_out = g_short_steer_pid.fMax_Out;
    p->curve_kp = g_curve_steer_pid.fKp;
    p->curve_kd = g_curve_steer_pid.fKd;
    p->curve_max_out = g_curve_steer_pid.fMax_Out;
    p->brake_kp = g_brake_steer_pid.fKp;
    p->brake_kd = g_brake_steer_pid.fKd;
    p->brake_max_out = g_brake_steer_pid.fMax_Out;
    p->s_curve_cruise = g_mc_s_curve_cruise_speed;
    p->s_curve_kp = 0.0f;
    p->s_curve_kd = 0.0f;
    p->s_curve_max_out = 0.0f;
    p->long_straight_cruise = g_mc_long_straight_cruise_speed;
    p->long_kp = g_long_steer_pid.fKp;
    p->long_kd = g_long_steer_pid.fKd;
    p->long_max_out = g_long_steer_pid.fMax_Out;
    p->launch_speed = g_mc_launch_speed;
    p->launch_seconds = g_mc_launch_seconds;
    p->left_speed_kp = g_speed_pid.fKp;
    p->left_speed_ki = g_speed_pid.fKi;
    p->left_speed_max_iout = g_speed_pid.fMax_Iout;
    p->left_speed_max_out = g_speed_pid.fMax_Out;
    p->right_speed_kp = g_curve_speed_pid.fKp;
    p->right_speed_ki = g_curve_speed_pid.fKi;
    p->right_speed_max_iout = g_curve_speed_pid.fMax_Iout;
    p->right_speed_max_out = g_curve_speed_pid.fMax_Out;
    p->launch_speed_kp = g_launch_speed_pid.fKp;
    p->launch_speed_ki = g_launch_speed_pid.fKi;
    p->launch_speed_max_iout = g_launch_speed_pid.fMax_Iout;
    p->launch_speed_max_out = g_launch_speed_pid.fMax_Out;
    p->no_s_start = g_mc_no_s_start;
    p->no_s_end = g_mc_no_s_end;
    p->force_curve_start = g_mc_force_curve_start;
    p->force_curve_end = g_mc_force_curve_end;
    p->force_curve_cruise = g_mc_force_curve_cruise_speed;
    p->roundabout_cruise = g_mc_roundabout_cruise_speed;
    p->roundabout_kp = g_roundabout_steer_pid.fKp;
    p->roundabout_kd = g_roundabout_steer_pid.fKd;
    p->roundabout_max_out = g_roundabout_steer_pid.fMax_Out;
    p->roundabout_speed_kp = g_roundabout_speed_pid.fKp;
    p->roundabout_speed_ki = g_roundabout_speed_pid.fKi;
    p->roundabout_speed_max_iout = g_roundabout_speed_pid.fMax_Iout;
    p->roundabout_speed_max_out = g_roundabout_speed_pid.fMax_Out;
}

static void sd_profile_apply(const SDProfilePayload *p)
{
    // 只有整条记录全部校验通过后才调用，保证失败时当前参数完全不变。
    g_mc_straight_cruise_speed = p->straight_cruise;
    g_mc_curve_cruise_speed = p->curve_cruise;
    g_mc_short_cruise_speed = p->short_cruise;
    g_mc_brake_cruise_speed = p->brake_cruise;
    g_mc_aim_row = p->aim_row;
    g_mc_steer_deadzone = p->steer_deadzone;
    g_mc_auto_run_timeout = p->auto_run_timeout;
    g_mc_gyro_kd = p->gyro_kd;
    g_mc_track_threshold = p->track_threshold;
    g_mc_otsu_min = p->otsu_min;
    g_mc_otsu_max = p->otsu_max;
    g_mc_dev_lpf_alpha = p->dev_lpf_alpha;
    g_mc_short_row_threshold = (int16)p->short_threshold;
    g_mc_curve_row_threshold = (int16)p->curve_threshold;
    g_straight_steer_pid.fKp = p->straight_kp;
    g_straight_steer_pid.fKd = p->straight_kd;
    g_straight_steer_pid.fMax_Out = p->straight_max_out;
    g_short_steer_pid.fKp = p->short_kp;
    g_short_steer_pid.fKd = p->short_kd;
    g_short_steer_pid.fMax_Out = p->short_max_out;
    g_curve_steer_pid.fKp = p->curve_kp;
    g_curve_steer_pid.fKd = p->curve_kd;
    g_curve_steer_pid.fMax_Out = p->curve_max_out;
    g_brake_steer_pid.fKp = p->brake_kp;
    g_brake_steer_pid.fKd = p->brake_kd;
    g_brake_steer_pid.fMax_Out = p->brake_max_out;
    g_mc_s_curve_cruise_speed = p->s_curve_cruise;
    // g_s_curve_steer_pid.fKp = p->s_curve_kp;
    // g_s_curve_steer_pid.fKd = p->s_curve_kd;
    // g_s_curve_steer_pid.fMax_Out = p->s_curve_max_out;
    g_mc_long_straight_cruise_speed = p->long_straight_cruise;
    g_long_steer_pid.fKp = p->long_kp;
    g_long_steer_pid.fKd = p->long_kd;
    g_long_steer_pid.fMax_Out = p->long_max_out;
    g_mc_launch_speed = p->launch_speed;
    g_mc_launch_seconds = p->launch_seconds;
    g_speed_pid.fKp = p->left_speed_kp;
    g_speed_pid.fKi = p->left_speed_ki;
    g_speed_pid.fMax_Iout = p->left_speed_max_iout;
    g_speed_pid.fMax_Out = p->left_speed_max_out;
    g_curve_speed_pid.fKp = p->right_speed_kp;
    g_curve_speed_pid.fKi = p->right_speed_ki;
    g_curve_speed_pid.fMax_Iout = p->right_speed_max_iout;
    g_curve_speed_pid.fMax_Out = p->right_speed_max_out;
    g_launch_speed_pid.fKp = p->launch_speed_kp;
    g_launch_speed_pid.fKi = p->launch_speed_ki;
    g_launch_speed_pid.fMax_Iout = p->launch_speed_max_iout;
    g_launch_speed_pid.fMax_Out = p->launch_speed_max_out;
    g_mc_no_s_start = p->no_s_start;
    g_mc_no_s_end = p->no_s_end;
    g_mc_force_curve_start = p->force_curve_start;
    g_mc_force_curve_end = p->force_curve_end;
    g_mc_force_curve_cruise_speed = p->force_curve_cruise;
    g_mc_roundabout_cruise_speed = p->roundabout_cruise;
    g_roundabout_steer_pid.fKp = p->roundabout_kp;
    g_roundabout_steer_pid.fKd = p->roundabout_kd;
    g_roundabout_steer_pid.fMax_Out = p->roundabout_max_out;
    g_roundabout_speed_pid.fKp = p->roundabout_speed_kp;
    g_roundabout_speed_pid.fKi = p->roundabout_speed_ki;
    g_roundabout_speed_pid.fMax_Iout = p->roundabout_speed_max_iout;
    g_roundabout_speed_pid.fMax_Out = p->roundabout_speed_max_out;
    MotionControl_ApplyParams();                                                // 同步算法内部值和OLED变量
}

static uint8 sd_profile_get_sector(SDProfileSlot slot, uint32 *sector)
{
    uint32 count = sd_get_block_count();
    uint32 offset;

    if(slot == SD_PROFILE_STABLE)      offset = SD_PROFILE_STABLE_OFFSET;
    else if(slot == SD_PROFILE_FAST)   offset = SD_PROFILE_FAST_OFFSET;
    else if(slot == SD_PROFILE_OTHER)  offset = SD_PROFILE_OTHER_OFFSET;
    else                               offset = SD_PROFILE_MAX_OFFSET;

    if(sector == NULL || count <= offset) return 0;
    *sector = count - offset;
    return 1;
}

static void sd_profile_encode(const SDProfilePayload *payload)
{
    uint32 magic = SD_PROFILE_MAGIC;
    uint16 version = SD_PROFILE_VERSION;
    uint16 payload_length = (uint16)sizeof(*payload);
    uint32 crc = sd_profile_crc32((const uint8 *)payload, payload_length);

    memset(demo_sd_buf, 0xFF, sizeof(demo_sd_buf));
    memcpy(&demo_sd_buf[0], &magic, sizeof(magic));
    memcpy(&demo_sd_buf[4], &version, sizeof(version));
    memcpy(&demo_sd_buf[6], &payload_length, sizeof(payload_length));
    memcpy(&demo_sd_buf[8], &crc, sizeof(crc));
    memcpy(&demo_sd_buf[SD_PROFILE_HEADER_SIZE], payload, sizeof(*payload));
}

static uint8 sd_profile_decode(SDProfilePayload *payload)
{
    uint32 magic;
    uint16 version;
    uint16 payload_length;
    uint32 stored_crc;
    uint32 calculated_crc;

    memcpy(&magic, &demo_sd_buf[0], sizeof(magic));
    memcpy(&version, &demo_sd_buf[4], sizeof(version));
    memcpy(&payload_length, &demo_sd_buf[6], sizeof(payload_length));
    memcpy(&stored_crc, &demo_sd_buf[8], sizeof(stored_crc));

    // 兼容旧存档：版本号相同但 payload 较短（旧结构缺末尾新字段）也允许载入，
    // 缺失字段（no_s_end）用默认值 0 填充；CRC 仍按记录长度校验。
    if(magic != SD_PROFILE_MAGIC
       || version != SD_PROFILE_VERSION
       || payload_length > sizeof(*payload)
       || SD_PROFILE_HEADER_SIZE + payload_length > SD_BLOCK_SIZE) return 0;

    memset(payload, 0, sizeof(*payload));
    memcpy(payload, &demo_sd_buf[SD_PROFILE_HEADER_SIZE], payload_length);
    calculated_crc = sd_profile_crc32((const uint8 *)payload, payload_length);
    if(stored_crc != calculated_crc) return 0;
    return sd_profile_payload_valid(payload);
}

static uint8 sd_profile_save(SDProfileSlot slot)
{
    uint32 sector;
    SDProfilePayload source;
    SDProfilePayload verify;

    if(!sd_profile_get_sector(slot, &sector)) return 0;
    sd_profile_capture(&source);
    if(!sd_profile_payload_valid(&source)) return 0;

    sd_profile_encode(&source);
    IWDG_ReloadCounter();
    if(sd_write_sector(demo_sd_buf, sector, 1) != 0) return 0;

    // 保存后立即回读，并重新检查标识、版本、长度、CRC和具体参数。
    memset(demo_sd_buf, 0, sizeof(demo_sd_buf));
    IWDG_ReloadCounter();
    if(sd_read_sector(demo_sd_buf, sector, 1) != 0) return 0;
    if(!sd_profile_decode(&verify)) return 0;
    return (memcmp(&source, &verify, sizeof(source)) == 0) ? 1 : 0;
}

static uint8 sd_profile_load(SDProfileSlot slot)
{
    uint32 sector;
    SDProfilePayload loaded;

    if(!sd_profile_get_sector(slot, &sector)) return 0;
    IWDG_ReloadCounter();
    if(sd_read_sector(demo_sd_buf, sector, 1) != 0) return 0;
    if(!sd_profile_decode(&loaded)) return 0;
    sd_profile_apply(&loaded);
    return 1;
}

static void sd_profile_show_result(const char *profile, const char *operation, uint8 success)
{
    uint8 wait_count;

    oled_clear();
    oled_show_string(0, 0, "SD Card");
    oled_show_string(0, 2, (char *)profile);
    oled_show_string(48, 2, (char *)operation);
    oled_show_string(0, 4, success ? "SUCCESS" : "FAILED");

    // 看门狗实际超时约 0.8 秒，结果页停留期间必须分段喂狗，避免被误判为程序卡死并复位。
    for(wait_count = 0; wait_count < 25; wait_count++)
    {
        IWDG_ReloadCounter();
        system_delay_ms(100);
    }

    MenuRender(1);
}

static void sd_stable_load(void)
{
    sd_profile_show_result("Stable", "Load", sd_profile_load(SD_PROFILE_STABLE));
}

static void sd_stable_save(void)
{
    sd_profile_show_result("Stable", "Save", sd_profile_save(SD_PROFILE_STABLE));
}

static void sd_fast_load(void)
{
    sd_profile_show_result("Fast", "Load", sd_profile_load(SD_PROFILE_FAST));
}

static void sd_fast_save(void)
{
    sd_profile_show_result("Fast", "Save", sd_profile_save(SD_PROFILE_FAST));
}

static void sd_other_load(void)
{
    sd_profile_show_result("Other", "Load", sd_profile_load(SD_PROFILE_OTHER));
}

static void sd_other_save(void)
{
    sd_profile_show_result("Other", "Save", sd_profile_save(SD_PROFILE_OTHER));
}

static void sd_max_load(void)
{
    sd_profile_show_result("Reverse", "Load", sd_profile_load(SD_PROFILE_MAX));
}

static void sd_max_save(void)
{
    sd_profile_show_result("Reverse", "Save", sd_profile_save(SD_PROFILE_MAX));
}

/*
 * 把 float 按两位小数写入字符串。
 * 不用 printf 的 %f，避免嵌入式工具链不支持浮点格式化。
 */
static void fmt_float2(char *out, float value)
{
    int16 ip;
    int16 fp;
    char sign = 0;

    if(value < 0.0f) { sign = 1; value = -value; }
    ip = (int16)value;
    fp = (int16)((value - (float)ip) * 100.0f + 0.5f);
    if(fp >= 100) { fp -= 100; ip++; }

    if(sign)
        sprintf(out, "-%d.%02d", ip, fp);
    else
        sprintf(out, "%d.%02d", ip, fp);
}

/*
 * sd_profile_send —— 把指定槽位存在 SD 卡上的参数通过 UART3 发给上位机。
 *
 * 文本协议（每行以 \r\n 结尾）：
 *   正常：===PROFILE:<label>=== 开头 → 每行 key=value → ===END=== 结束
 *   失败：===PROFILE:<label>:NO DATA===
 * 波特率 SD_PROFILE_UART_BAUD。末字节发送完成后再调用 debug_init() 恢复调试串口，
 * 防止重初始化 UART3 截断协议包尾的换行。
 * 只读取并发送，不修改任何运行参数。
 */
static void sd_profile_wait_uart_tx_complete(void)
{
    /* uart_printf() 仅保证最后一个字节写入数据寄存器；这里等待其真正发出。 */
    while((((USART_TypeDef *)uart_index[UART_3])->STATR & USART_FLAG_TC) == 0)
    {
    }
}

static uint8 sd_profile_send(SDProfileSlot slot, const char *label)
{
    uint32 sector;
    SDProfilePayload loaded;
    char tmp[16];
    uint8 ok = 0;

    uart_rx_interrupt(UART_3, 0);
    uart_init(UART_3, SD_PROFILE_UART_BAUD,
              UART3_MAP0_TX_B10, UART3_MAP0_RX_B11);

    IWDG_ReloadCounter();
    if(sd_profile_get_sector(slot, &sector)
       && sd_read_sector(demo_sd_buf, sector, 1) == 0
       && sd_profile_decode(&loaded))
    {
        uart_printf(UART_3, "===PROFILE:%s===\r\n", label);
        uart_printf(UART_3, "straight_cruise=%d\r\n", loaded.straight_cruise);
        uart_printf(UART_3, "curve_cruise=%d\r\n", loaded.curve_cruise);
        uart_printf(UART_3, "short_cruise=%d\r\n", loaded.short_cruise);
        uart_printf(UART_3, "brake_cruise=%d\r\n", loaded.brake_cruise);
        uart_printf(UART_3, "aim_row=%d\r\n", loaded.aim_row);
        uart_printf(UART_3, "steer_deadzone=%d\r\n", loaded.steer_deadzone);
        uart_printf(UART_3, "auto_run_timeout=%d\r\n", loaded.auto_run_timeout);
        uart_printf(UART_3, "gyro_kd=%d\r\n", loaded.gyro_kd);
        uart_printf(UART_3, "track_threshold=%d\r\n", loaded.track_threshold);
        uart_printf(UART_3, "otsu_min=%d\r\n", loaded.otsu_min);
        uart_printf(UART_3, "otsu_max=%d\r\n", loaded.otsu_max);

        fmt_float2(tmp, loaded.dev_lpf_alpha);
        uart_printf(UART_3, "dev_lpf_alpha=%s\r\n", tmp);
        uart_printf(UART_3, "curve_row_threshold=%d\r\n", (int16)loaded.curve_threshold);
        uart_printf(UART_3, "short_row_threshold=%d\r\n", (int16)loaded.short_threshold);
        fmt_float2(tmp, loaded.straight_kp);
        uart_printf(UART_3, "straight_kp=%s\r\n", tmp);
        fmt_float2(tmp, loaded.straight_kd);
        uart_printf(UART_3, "straight_kd=%s\r\n", tmp);
        fmt_float2(tmp, loaded.straight_max_out);
        uart_printf(UART_3, "straight_max_out=%s\r\n", tmp);
        fmt_float2(tmp, loaded.short_kp);
        uart_printf(UART_3, "short_kp=%s\r\n", tmp);
        fmt_float2(tmp, loaded.short_kd);
        uart_printf(UART_3, "short_kd=%s\r\n", tmp);
        fmt_float2(tmp, loaded.short_max_out);
        uart_printf(UART_3, "short_max_out=%s\r\n", tmp);
        fmt_float2(tmp, loaded.curve_kp);
        uart_printf(UART_3, "curve_kp=%s\r\n", tmp);
        fmt_float2(tmp, loaded.curve_kd);
        uart_printf(UART_3, "curve_kd=%s\r\n", tmp);
        fmt_float2(tmp, loaded.curve_max_out);
        uart_printf(UART_3, "curve_max_out=%s\r\n", tmp);
        fmt_float2(tmp, loaded.brake_kp);
        uart_printf(UART_3, "brake_kp=%s\r\n", tmp);
        fmt_float2(tmp, loaded.brake_kd);
        uart_printf(UART_3, "brake_kd=%s\r\n", tmp);
        fmt_float2(tmp, loaded.brake_max_out);
        uart_printf(UART_3, "brake_max_out=%s\r\n", tmp);
        uart_printf(UART_3, "s_curve_cruise=%d\r\n", loaded.s_curve_cruise);
        fmt_float2(tmp, loaded.s_curve_kp);
        uart_printf(UART_3, "s_curve_kp=%s\r\n", tmp);
        fmt_float2(tmp, loaded.s_curve_kd);
        uart_printf(UART_3, "s_curve_kd=%s\r\n", tmp);
        fmt_float2(tmp, loaded.s_curve_max_out);
        uart_printf(UART_3, "s_curve_max_out=%s\r\n", tmp);
        uart_printf(UART_3, "long_straight_cruise=%d\r\n", loaded.long_straight_cruise);
        fmt_float2(tmp, loaded.long_kp);
        uart_printf(UART_3, "long_kp=%s\r\n", tmp);
        fmt_float2(tmp, loaded.long_kd);
        uart_printf(UART_3, "long_kd=%s\r\n", tmp);
        fmt_float2(tmp, loaded.long_max_out);
        uart_printf(UART_3, "long_max_out=%s\r\n", tmp);
        uart_printf(UART_3, "launch_speed=%d\r\n", loaded.launch_speed);
        fmt_float2(tmp, loaded.launch_seconds);
        uart_printf(UART_3, "launch_seconds=%s\r\n", tmp);
        fmt_float2(tmp, loaded.left_speed_kp);
        uart_printf(UART_3, "left_speed_kp=%s\r\n", tmp);
        fmt_float2(tmp, loaded.left_speed_ki);
        uart_printf(UART_3, "left_speed_ki=%s\r\n", tmp);
        fmt_float2(tmp, loaded.left_speed_max_iout);
        uart_printf(UART_3, "left_speed_max_iout=%s\r\n", tmp);
        fmt_float2(tmp, loaded.left_speed_max_out);
        uart_printf(UART_3, "left_speed_max_out=%s\r\n", tmp);
        fmt_float2(tmp, loaded.right_speed_kp);
        uart_printf(UART_3, "right_speed_kp=%s\r\n", tmp);
        fmt_float2(tmp, loaded.right_speed_ki);
        uart_printf(UART_3, "right_speed_ki=%s\r\n", tmp);
        fmt_float2(tmp, loaded.right_speed_max_iout);
        uart_printf(UART_3, "right_speed_max_iout=%s\r\n", tmp);
        fmt_float2(tmp, loaded.right_speed_max_out);
        uart_printf(UART_3, "right_speed_max_out=%s\r\n", tmp);
        fmt_float2(tmp, loaded.launch_speed_kp);
        uart_printf(UART_3, "launch_speed_kp=%s\r\n", tmp);
        fmt_float2(tmp, loaded.launch_speed_ki);
        uart_printf(UART_3, "launch_speed_ki=%s\r\n", tmp);
        fmt_float2(tmp, loaded.launch_speed_max_iout);
        uart_printf(UART_3, "launch_speed_max_iout=%s\r\n", tmp);
        fmt_float2(tmp, loaded.launch_speed_max_out);
        uart_printf(UART_3, "launch_speed_max_out=%s\r\n", tmp);
        fmt_float2(tmp, loaded.no_s_start);
        uart_printf(UART_3, "no_s_start=%s\r\n", tmp);
        fmt_float2(tmp, loaded.no_s_end);
        uart_printf(UART_3, "no_s_end=%s\r\n", tmp);
        fmt_float2(tmp, loaded.force_curve_start);
        uart_printf(UART_3, "force_curve_start=%s\r\n", tmp);
        fmt_float2(tmp, loaded.force_curve_end);
        uart_printf(UART_3, "force_curve_end=%s\r\n", tmp);
        uart_printf(UART_3, "force_curve_cruise=%d\r\n", loaded.force_curve_cruise);
        uart_printf(UART_3, "roundabout_cruise=%d\r\n", loaded.roundabout_cruise);
        fmt_float2(tmp, loaded.roundabout_kp);
        uart_printf(UART_3, "roundabout_kp=%s\r\n", tmp);
        fmt_float2(tmp, loaded.roundabout_kd);
        uart_printf(UART_3, "roundabout_kd=%s\r\n", tmp);
        fmt_float2(tmp, loaded.roundabout_max_out);
        uart_printf(UART_3, "roundabout_max_out=%s\r\n", tmp);
        fmt_float2(tmp, loaded.roundabout_speed_kp);
        uart_printf(UART_3, "roundabout_speed_kp=%s\r\n", tmp);
        fmt_float2(tmp, loaded.roundabout_speed_ki);
        uart_printf(UART_3, "roundabout_speed_ki=%s\r\n", tmp);
        fmt_float2(tmp, loaded.roundabout_speed_max_iout);
        uart_printf(UART_3, "roundabout_speed_max_iout=%s\r\n", tmp);
        fmt_float2(tmp, loaded.roundabout_speed_max_out);
        uart_printf(UART_3, "roundabout_speed_max_out=%s\r\n", tmp);
        uart_printf(UART_3, "===END===\r\n");
        ok = 1;
    }
    else
    {
        uart_printf(UART_3, "===PROFILE:%s:NO DATA===\r\n", label);
    }
    IWDG_ReloadCounter();

    sd_profile_wait_uart_tx_complete();
    debug_init();
    return ok;
}

static void sd_stable_send(void)
{
    sd_profile_show_result("Stable", "Send", sd_profile_send(SD_PROFILE_STABLE, "stable data"));
}

static void sd_fast_send(void)
{
    sd_profile_show_result("Fast", "Send", sd_profile_send(SD_PROFILE_FAST, "fast data"));
}

static void sd_max_send(void)
{
    sd_profile_show_result("Reverse", "Send", sd_profile_send(SD_PROFILE_MAX, "reverse data"));
}

static void sd_other_send(void)
{
    sd_profile_show_result("Other", "Send", sd_profile_send(SD_PROFILE_OTHER, "other data"));
}

// ======================== 数据页显示变量 ========================
int16 disp_dev  = 0;
float disp_gyro = 0.0f;
float disp_pd_output = 0.0f;
float disp_gyro_output = 0.0f;
    int16 disp_encoder_left_speed = 0;
    int16 disp_encoder_right_speed = 0;
    float disp_lock_row = -1.0f;
char disp_road[8] = "STR";
int16 disp_motor_left = 0;
int16 disp_motor_right = 0;
static char disp_record_frames[8] = "0";
static char disp_record_sd[9] = "READY";
static int16 g_record_last_switch = 0;

// 刷新 Data 页面数据（main 循环中调用）
void data_page_update(void)
{
    MotionControlStatus status;
    MotionControl_GetStatus(&status);

    disp_dev = status.deviation;
    disp_pd_output = status.pd_output;
    disp_gyro_output = status.gyro_output;
    disp_encoder_left_speed = status.encoder_left_speed;
    disp_encoder_right_speed = status.encoder_right_speed;
    disp_lock_row = status.lock_row;
    if (status.roundabout_state > 0)
    {
        snprintf(disp_road, sizeof(disp_road), "RND%d%c",
                 (int)status.roundabout_state,
                 (status.roundabout_side == 1) ? 'L' : ((status.roundabout_side == 2) ? 'R' : ' '));
    }
    else if (status.cross_active)
        strcpy(disp_road, "CROSS ");
    else if (status.road_type == MC_ROAD_S_CURVE)
        strcpy(disp_road, "SCURV ");
    else if (status.road_type == MC_ROAD_CURVE)
        strcpy(disp_road, "CURVE ");
    else if (status.road_type == MC_ROAD_BIG_BRAKE)
        strcpy(disp_road, "BBRK  ");
    else if (status.road_type == MC_ROAD_SMALL_BRAKE)
        strcpy(disp_road, "SBRK  ");
    else if (status.road_type == MC_ROAD_LONG_STRAIGHT)
        strcpy(disp_road, "LONG  ");
    else
        strcpy(disp_road, "SHORT ");
    // 直接显示控制器最终下发值：正数=正转，负数=反转，0=停止。
    disp_motor_left = status.motor_left;
    disp_motor_right = status.motor_right;
    // 显示控制器实际使用的 Z 轴角速度。
    disp_gyro = status.gyro_z;
}

// 刷新Record Run页：这里只更新OLED绑定变量，写卡工作由sd_record模块完成。
static void record_run_page_update(void)
{
    SDRecordStatus record;
    MotionControlStatus motion;

    SDRecord_Service();
    SDRecord_GetStatus(&record);
    MotionControl_GetStatus(&motion);

    snprintf(disp_record_frames, sizeof(disp_record_frames), "%lu",
             (unsigned long)record.frames);

    if(record.state == SD_RECORD_STATE_REC)
        strcpy(disp_record_sd, "REC");
    else if(record.state == SD_RECORD_STATE_FULL)
        strcpy(disp_record_sd, "FULL");
    else if(record.state == SD_RECORD_STATE_LINE_LOST)
        strcpy(disp_record_sd, "LOST");
    else if(record.state == SD_RECORD_STATE_TIMEOUT)
        strcpy(disp_record_sd, "TIMEOUT");
    else if(record.state == SD_RECORD_STATE_ERROR)
        strcpy(disp_record_sd, "ERROR");
    else if(record.state == SD_RECORD_STATE_STOP)
        strcpy(disp_record_sd, "STOP");
    else
        strcpy(disp_record_sd, "READY");

    // 超时或丢线时Motion Control已自动停车，把页面开关同步为Off。
    if(g_record_run_switch && motion.mode != MC_MODE_AUTO_RUN
       && record.state != SD_RECORD_STATE_FULL)
        g_record_run_switch = 0;

    if(g_record_last_switch != g_record_run_switch)
    {
        g_record_last_switch = g_record_run_switch;
        MenuRender(1);
    }
}

void menu_dynamic_page_update(void)
{
    if(navigate[cntpage] == &record_run_page)
        record_run_page_update();
    else
        data_page_update();
}

// ======================== 回调函数 ========================

// 所有 OLED 参数共用一个入口：统一限幅并同步到 MotionControl 内部。
static void motion_params_changed(void) { MotionControl_ApplyParams(); }

// 常规/直道速度PI调节：调节参数源 g_speed_pid
static void speed_pid_changed(void)
{
    MotionControl_ApplyParams();
}

// 弯道速度PI调节：调节参数源 g_curve_speed_pid
static void curve_speed_pid_changed(void)
{
    MotionControl_ApplyParams();
}

// 环岛速度PI调节：调节参数源 g_roundabout_speed_pid
static void roundabout_speed_pid_changed(void)
{
    MotionControl_ApplyParams();
}

// 起步速度PI调节：调节参数源 g_launch_speed_pid
static void launch_pid_changed(void)
{
    MotionControl_ApplyParams();
}

// Auto Run 开关回调：ON 使能巡线，OFF 停止电机
// 超时或出线后必须退出重进才能重新开启
static void auto_run_operate(void) {
    if (g_auto_run_switch) {
        MotionControlStatus status;
        MotionControl_GetStatus(&status);
        if (status.auto_run_locked) {
            g_auto_run_switch = 0;  // 已锁，拒绝开启
            return;
        }
        MotionControl_SetMode(MC_MODE_AUTO_RUN);
    } else {
        MotionControl_SetMode(MC_MODE_IDLE);
    }
}

// 保存运动控制参数到 Flash
// Record Run与Auto Run共用完全相同的巡线控制，只额外开启SD逐帧记录。
static void record_run_operate(void)
{
    if(g_record_run_switch)
    {
        MotionControlStatus status;
        MotionControl_GetStatus(&status);
        if(status.auto_run_locked || SDRecord_Start() != 0)
        {
            g_record_run_switch = 0;
            return;
        }
        MotionControl_SetMode(MC_MODE_AUTO_RUN);
    }
    else
    {
        MotionControl_Stop();
        SDRecord_Stop();
    }
}

void record_run_leave(void)
{
    MotionControl_Stop();
    SDRecord_Stop();
    SDRecord_Service();
    g_record_run_switch = 0;
    g_record_last_switch = 0;
}

void mc_param_save_callback(void)
{
    mc_param_save_to_flash();
}

// ======================== Auto Run 发车前摄像头预览 ========================

/*
 * 进入 Auto Run 时先确认摄像头图像。
 * ENTER 进入 Run On/Off 页面；LEAVE 直接回主菜单。
 * 预览循环结束后不再调用 oled_show_gray_image_flip()，因此 Run On 时
 * OLED 不会显示摄像头图像，不占用额外显示算力。
 */
static void auto_run_camera_preview(void)
{
    MotionControlStatus status;
    MotionControl_SetMode(MC_MODE_CAMERA_PREVIEW);
    oled_clear();
    oled_show_string(0, 0, "Camera Preview");
    oled_show_string(0, 2, "ENTER: Auto Run");
    oled_show_string(0, 4, "LEAVE: Main Menu");

    while(1)
    {
        char key = key_scan();

        // 返回键：保持在主菜单（本函数由主菜单入口调用）。
        if(key == 6)
        {
            break;
        }

        // 确认键：进入原有 Auto Run 的 Run On/Off 页面。
        if(key == 5)
        {
            MotionControl_SetMode(MC_MODE_IDLE);
            navigate[cntpage + 1] = &auto_run_page;
            cntpage++;
            auto_run_page.pos = 0;
            MenuRender(1);
            return;
        }
        // KEY3：加大 OtsuMax；KEY4：减小 OtsuMax（实时生效，不需要退出菜单）
        if(key == 3)
        {
            if(g_mc_otsu_max < 255) g_mc_otsu_max++;
            MotionControl_ApplyParams();
        }
        if(key == 4)
        {
            if(g_mc_otsu_max > g_mc_otsu_min) g_mc_otsu_max--;
            MotionControl_ApplyParams();
        }

        if(mt9v03x_finish_flag)
        {
            // 算法处理 MC_IMAGE_H(70) 行；OLED 垂直翻转，row 0(近车)在底部。
            MotionControl_ProcessFrame();
            MotionControl_GetStatus(&status);
            oled_show_gray_image_flip(
                0, 0,
                status.processed_image,
                MC_IMAGE_W, MC_IMAGE_H,
                128, 64,
                status.otsu_threshold);
            // 左上角：当前 OtsuMax 上限（KEY3/KEY4 可调）
            char max_disp[4];
            sprintf(max_disp, "%3d", (int)g_mc_otsu_max);
            oled_show_string(0, 0, max_disp);
            // 右上角：大津法算法原始结果（限幅前）
            char raw_disp[4];
            sprintf(raw_disp, "%3d", (int)status.otsu_raw);
            oled_show_string(110, 0, raw_disp);
        }

        IWDG_ReloadCounter();
    }

    MotionControl_SetMode(MC_MODE_IDLE);
    MenuRender(1);
}

extern void mt9v03x_dvp_handler(void);            /* dvp.c 中定义，头文件未声明 */

void motor_test_page(void)
{
    // K1/K2 切换选中（速度行 sel=0，轮项 sel=1..4，首尾循环）。
    // K3/K4：选中速度行=加减速；选中轮项=正转/反转（立即启动）。
    // K5 确定执行（单轮正转，BOTH按项名定方向）；K6 退出。
    static const char * const opts[] = {
        "LEFT",         // 0 左轮
        "RIGHT",        // 1 右轮
        "BOTH FWD",     // 2 左右同时正转
        "BOTH REV"      // 3 左右同时反转
    };
    uint8 sel = 0;                      // 当前选中 0=LEFT 1=RIGHT 2=BOTH FWD 3=BOTH REV
    int16 test_speed = MOTOR_TEST_SPEED_DEFAULT;
    char buf[17];

    // 进入后暂停巡线和转向环；每次只测一个电机，方向与接线更容易确认。
    MotionControl_SetMode(MC_MODE_MOTOR_TEST);
    oled_clear();

    while(1)
    {
        char key = key_scan();
        if(key == 1) {
            sel = (sel == 0) ? 4 : sel - 1;     // K1 上移，到底回绕
        } else if(key == 2) {
            sel = (sel == 4) ? 0 : sel + 1;     // K2 下移，到顶回绕
        } else if(key == 3) {
            if(sel == 0) {              // 速度行：加速
                test_speed += 10;
                if(test_speed > 2000) test_speed = 2000;
            } else if(sel == 4) {       // BOTH REV 反向（K3 反转两轮）
                MotionControl_SetMotorTest(-test_speed, -test_speed);
            } else {                     // 轮项(LEFT/RIGHT/BOTH)：正转并启动
                if(sel == 1)      MotionControl_SetMotorTest( test_speed, 0);        // LEFT
                else if(sel == 2) MotionControl_SetMotorTest(0,  test_speed);        // RIGHT
                else if(sel == 3) MotionControl_SetMotorTest( test_speed,  test_speed); // BOTH
            }
        } else if(key == 4) {
            if(sel == 0) {              // 速度行：减速
                test_speed -= 10;
                if(test_speed < 0) test_speed = 0;
            } else if(sel == 4) {       // BOTH REV 反向（K4 反转两轮）
                MotionControl_SetMotorTest(-test_speed, -test_speed);
            } else {                    // 轮项(LEFT/RIGHT/BOTH)：反转并启动
                if(sel == 1)      MotionControl_SetMotorTest(-test_speed, 0);        // LEFT
                else if(sel == 2) MotionControl_SetMotorTest(0, -test_speed);        // RIGHT
                else if(sel == 3) MotionControl_SetMotorTest(-test_speed, -test_speed); // BOTH
            }
        } else if(key == 5) {
            // K5 确定执行：速度行不动作；单轮正转；BOTH 按项名定方向（FWD正转 / REV反转）
            if(sel == 1)      MotionControl_SetMotorTest( test_speed, 0);   // LEFT
            else if(sel == 2) MotionControl_SetMotorTest(0,  test_speed);   // RIGHT
            else if(sel == 3) MotionControl_SetMotorTest( test_speed,  test_speed);   // BOTH FWD
            else if(sel == 4) MotionControl_SetMotorTest(-test_speed, -test_speed);   // BOTH REV
        } else if(key == 6)
        {
            break;
        }

        // 实时状态：行0 实测count，行1 实际PWM；行2 目标转速(可选中 sel=0)；行3-6 轮选项(sel=1..4)
        MotionControlStatus st;
        MotionControl_GetStatus(&st);
        snprintf(buf, sizeof(buf), "C L%5d R%5d",
                 (int)st.encoder_left_speed, (int)st.encoder_right_speed);
        oled_show_string(0, 0, buf);
        snprintf(buf, sizeof(buf), "P L%5d R%5d",
                 (int)st.motor_left, (int)st.motor_right);
        oled_show_string(0, 1, buf);
        // 行2：目标转速（可选中 sel=0，K3/K4 加减）
        snprintf(buf, sizeof(buf), "%cSpd%6d", (sel == 0) ? '>' : ' ', (int)test_speed);
        oled_show_string(0, 2, buf);
        // 行3~6：四个轮选项（sel=1..4 对应 opts[0..3]）
        for(uint8 i = 0; i < 4; i++)
        {
            snprintf(buf, sizeof(buf), "%c %-8s", (sel == i + 1) ? '>' : ' ', opts[i]);
            oled_show_string(0, 3 + i, buf);
        }
        IWDG_ReloadCounter();
    }

    // 先停车，再把电机控制权交还正常巡线算法。
    MotionControl_SetMode(MC_MODE_IDLE);
    MenuRender(1);
}

// ======================== 出线测试页面 ========================

void track_test_page(void)
{
    char buf[17];
    MotionControlStatus status;
    uint8 valid;
    uint8 avg;

    MotionControl_SetMode(MC_MODE_CAMERA_PREVIEW);
    oled_clear();
    oled_show_string(0, 0, "Track Test");
    oled_show_string(0, 2, "OutTrack: --");
    oled_show_string(0, 4, "Avg: ---");

    while(1)
    {
        if(key_scan() == 6) break;

        if(mt9v03x_finish_flag)
        {
            MotionControl_ProcessFrame();
            MotionControl_GetStatus(&status);
            valid = status.line_valid;
            avg = status.near_avg;

            snprintf(buf, sizeof(buf), "OutTrack: %s", valid ? " NO" : "YES");
            oled_show_string(0, 2, buf);

            snprintf(buf, sizeof(buf), "Avg: %3u", avg);
            oled_show_string(0, 4, buf);
        }

        system_delay_ms(20);
        IWDG_ReloadCounter();
    }

    MotionControl_SetMode(MC_MODE_IDLE);
    MenuRender(1);
}

/* 编码器查看页：实时显示左右编码器原始计数值（逐飞 encoder_get_count 返回值）。
 * K6 退出。 */
void encoder_view_page(void)
{
    char buf[17];

    MotionControl_SetMode(MC_MODE_IDLE);
    oled_clear();
    oled_show_string(0, 0, "ENC Count");
    oled_show_string(0, 2, "L 0");
    oled_show_string(0, 4, "R 0");

    while(1)
    {
        if(key_scan() == 6) break;

        int16 left_cnt  = encoder_get_count(TIM1_ENCOEDER);
        int16 right_cnt = encoder_get_count(TIM8_ENCOEDER);

        snprintf(buf, sizeof(buf), "L %d", (int)left_cnt);
        oled_show_string(0, 2, buf);
        snprintf(buf, sizeof(buf), "R %d", (int)right_cnt);
        oled_show_string(0, 4, buf);

        system_delay_ms(20);
        IWDG_ReloadCounter();
    }

    MenuRender(1);
}

// ======================== 菜单初始化 ========================

void menu_demo_init(void)
{
    // ---- 首页 ----
    add_subpage(&main_page, " Speed Tune",    &speed_page);
    add_subpage(&main_page, " Drive Tune",    &drive_tune_page);
    add_subpage(&main_page, " Data",         &data_page);
    add_func(&main_page,  " Enc Count",     encoder_view_page);
    add_func(&main_page,  " Motor Test",     motor_test_page);
    add_func(&main_page,  " Track Test",     track_test_page);
    add_func(&main_page,  " Auto Run",       auto_run_camera_preview);
    add_subpage(&main_page, " SD Card",      &sd_card_page);

    // ---- SD参数版本：稳定/快速/极致各自可读取或覆盖保存 ----
    add_subpage(&sd_card_page, " Stable", &sd_stable_page);
    add_subpage(&sd_card_page, " Fast", &sd_fast_page);
    add_subpage(&sd_card_page, " Reverse", &sd_max_page);
    add_subpage(&sd_card_page, " Other", &sd_other_page);
    add_subpage(&sd_card_page, " Record Run", &record_run_page);
    add_func(&sd_card_page, " Playback", SDRecord_Playback);
    add_func(&sd_stable_page, " Load", sd_stable_load);
    add_func(&sd_stable_page, " Save", sd_stable_save);
    add_func(&sd_stable_page, " Send", sd_stable_send);
    add_func(&sd_fast_page, " Load", sd_fast_load);
    add_func(&sd_fast_page, " Save", sd_fast_save);
    add_func(&sd_fast_page, " Send", sd_fast_send);
    add_func(&sd_max_page, " Load", sd_max_load);
    add_func(&sd_max_page, " Save", sd_max_save);
    add_func(&sd_max_page, " Send", sd_max_send);
    add_func(&sd_other_page, " Load", sd_other_load);
    add_func(&sd_other_page, " Save", sd_other_save);
    add_func(&sd_other_page, " Send", sd_other_send);

    // ---- 训练记录页：3项，不滚动。Run On后运行逻辑与Auto Run一致。 ----
    record_run_page.dymantic_page = 1;
    add_switc(&record_run_page, "Run", &g_record_run_switch, record_run_operate);
    add_text(&record_run_page, "Frames", disp_record_frames);
    add_text(&record_run_page, "SD", disp_record_sd);

    // ---- 速度与寻线参数页 ----
    add_value(&speed_page, "AimRow", &g_mc_aim_row, 1, motion_params_changed);
    add_value(&speed_page, "DeadZone", &g_mc_steer_deadzone, 1, motion_params_changed);
    add_value_uint8(&speed_page, "TrackTH", &g_mc_track_threshold, 1, motion_params_changed);
    add_value_uint8(&speed_page, "OtsuMin", &g_mc_otsu_min, 1, motion_params_changed);
    add_value_uint8(&speed_page, "OtsuMax", &g_mc_otsu_max, 1, motion_params_changed);
    add_value(&speed_page, "RunTime", &g_mc_auto_run_timeout, 1, motion_params_changed);
    add_value_float_format(&speed_page, "DevAlpha", &g_mc_dev_lpf_alpha,
                           0.05f, 1, 2, motion_params_changed);
    add_value(&speed_page, "LaunchSpeed", &g_mc_launch_speed, 100, motion_params_changed);
    add_value_float_format(&speed_page, "LaunchTime", &g_mc_launch_seconds,
                           0.05f, 1, 2, motion_params_changed);
    // 目前不使用S弯道：NoSStart / NoSEnd 不再挂载到 Speed 菜单
    // add_value_float_format(&speed_page, "NoSStart", &g_mc_no_s_start,
    //                        0.1f, 2, 1, motion_params_changed);
    // add_value_float_format(&speed_page, "NoSEnd", &g_mc_no_s_end,
    //                        0.1f, 2, 1, motion_params_changed);
    add_value_float_format(&speed_page, "CrvStart", &g_mc_force_curve_start,
                           0.1f, 2, 1, motion_params_changed);
    add_value_float_format(&speed_page, "CrvEnd", &g_mc_force_curve_end,
                           0.1f, 2, 1, motion_params_changed);
    add_value(&speed_page, "FrcCruise", &g_mc_force_curve_cruise_speed, 5, motion_params_changed);
    add_func(&speed_page, " [Save Flash]", mc_param_save_callback);

    // ---- 驱动调参总页（可滚动；包含速度 PI 和各道路转向 PD） ----
    add_subpage(&drive_tune_page, " Straight", &straight_tune_page);
    add_subpage(&drive_tune_page, " L-Straight", &long_straight_tune_page);
    add_subpage(&drive_tune_page, " Brake", &brake_tune_page);
    add_subpage(&drive_tune_page, " Short", &short_tune_page);
    add_subpage(&drive_tune_page, " Curve", &curve_tune_page);
    add_subpage(&drive_tune_page, " Roundabout", &roundabout_tune_page);
    // 目前不使用S弯道：S-Curve 调参页不再挂载到 Drive Tune 菜单
    // add_subpage(&drive_tune_page, " S-Curve", &s_curve_tune_page);
    add_subpage(&drive_tune_page, " Speed PID", &speed_pid_page);
    add_subpage(&drive_tune_page, " Curve Spd", &curve_speed_pid_page);
    add_subpage(&drive_tune_page, " Rnd Spd", &roundabout_speed_pid_page);
    add_subpage(&drive_tune_page, " Launch Spd", &launch_speed_pid_page);
    add_value(&drive_tune_page, "CurveRow", &g_mc_curve_row_threshold, 1, motion_params_changed);
    add_value(&drive_tune_page, "ShortRow", &g_mc_short_row_threshold, 1, motion_params_changed);
    add_value(&drive_tune_page, "GyroKd",
              &g_mc_gyro_kd, 1, motion_params_changed);
    add_func(&drive_tune_page, " [Save Flash]", mc_param_save_callback);

    // ---- 直道参数页：Cruise + 完整PD（共5项） ----
    add_value(&straight_tune_page, "Cruise",
              &g_mc_straight_cruise_speed, 5, motion_params_changed);
    add_value_float_format(&straight_tune_page, "Kp",
                           &g_straight_steer_pid.fKp,
                           0.5f, 3, 1, motion_params_changed);
    add_value_float_format(&straight_tune_page, "Kd",
                           &g_straight_steer_pid.fKd,
                           0.5f, 3, 1, motion_params_changed);
    add_value_float_format(&straight_tune_page, "MaxOut",
                           &g_straight_steer_pid.fMax_Out,
                           100.0f, 5, 1, motion_params_changed);

    // ---- 长直道参数页：Cruise + 完整PD（共5项，默认复用直道，可独立调节） ----
    add_value(&long_straight_tune_page, "Cruise",
              &g_mc_long_straight_cruise_speed, 5, motion_params_changed);
    add_value_float_format(&long_straight_tune_page, "Kp",
                           &g_long_steer_pid.fKp,
                           0.5f, 3, 1, motion_params_changed);
    add_value_float_format(&long_straight_tune_page, "Kd",
                           &g_long_steer_pid.fKd,
                           0.5f, 3, 1, motion_params_changed);
    add_value_float_format(&long_straight_tune_page, "MaxOut",
                           &g_long_steer_pid.fMax_Out,
                           100.0f, 5, 1, motion_params_changed);

    // ---- 短直道参数页：Cruise + 完整PD（共5项，暂同直道） ----
    add_value(&short_tune_page, "Cruise",
              &g_mc_short_cruise_speed, 5, motion_params_changed);
    add_value_float_format(&short_tune_page, "Kp",
                           &g_short_steer_pid.fKp,
                           0.5f, 3, 1, motion_params_changed);
    add_value_float_format(&short_tune_page, "Kd",
                           &g_short_steer_pid.fKd,
                           0.5f, 3, 1, motion_params_changed);
    add_value_float_format(&short_tune_page, "MaxOut",
                           &g_short_steer_pid.fMax_Out,
                           100.0f, 5, 1, motion_params_changed);

    // ---- 弯道参数页：Cruise + 完整PD（共5项） ----
    add_value(&curve_tune_page, "Cruise",
              &g_mc_curve_cruise_speed, 5, motion_params_changed);
    add_value_float_format(&curve_tune_page, "Kp",
                           &g_curve_steer_pid.fKp,
                           0.5f, 3, 1, motion_params_changed);
    add_value_float_format(&curve_tune_page, "Kd",
                           &g_curve_steer_pid.fKd,
                           0.5f, 3, 1, motion_params_changed);
    add_value_float_format(&curve_tune_page, "MaxOut",
                           &g_curve_steer_pid.fMax_Out,
                           100.0f, 5, 1, motion_params_changed);

    // ---- 大减速参数页：Cruise + 完整PD（共5项） ----
    add_value(&brake_tune_page, "Cruise",
              &g_mc_brake_cruise_speed, 5, motion_params_changed);
    add_value_float_format(&brake_tune_page, "Kp",
                           &g_brake_steer_pid.fKp,
                           0.5f, 3, 1, motion_params_changed);
    add_value_float_format(&brake_tune_page, "Kd",
                           &g_brake_steer_pid.fKd,
                           0.5f, 3, 1, motion_params_changed);
    add_value_float_format(&brake_tune_page, "MaxOut",
                           &g_brake_steer_pid.fMax_Out,
                           100.0f, 5, 1, motion_params_changed);

    // ---- S弯道参数页：当前不使用，已注释 ----
    /*
    add_value(&s_curve_tune_page, "Cruise",
              &g_mc_s_curve_cruise_speed, 5, motion_params_changed);
    add_value_float_format(&s_curve_tune_page, "Kp",
                           &g_s_curve_steer_pid.fKp,
                           0.5f, 3, 1, motion_params_changed);
    add_value_float_format(&s_curve_tune_page, "Kd",
                           &g_s_curve_steer_pid.fKd,
                           0.5f, 3, 1, motion_params_changed);
    add_value_float_format(&s_curve_tune_page, "MaxOut",
                           &g_s_curve_steer_pid.fMax_Out,
                           100.0f, 5, 1, motion_params_changed);
    */

    // ---- 常规/直道速度PI参数页：调节参数源 g_speed_pid ----
    add_value_float_format(&speed_pid_page, "Kp", &g_speed_pid.fKp,
                           1.0f, 3, 0, speed_pid_changed);
    add_value_float_format(&speed_pid_page, "Ki", &g_speed_pid.fKi,
                           0.1f, 3, 1, speed_pid_changed);
    add_value_float_format(&speed_pid_page, "MaxI", &g_speed_pid.fMax_Iout,
                           100.0f, 5, 0, speed_pid_changed);
    add_value_float_format(&speed_pid_page, "MaxOut", &g_speed_pid.fMax_Out,
                           100.0f, 5, 0, speed_pid_changed);

    // ---- 弯道专属速度PI参数页：形式二独立子页，调节参数源 g_curve_speed_pid ----
    add_value_float_format(&curve_speed_pid_page, "Kp", &g_curve_speed_pid.fKp,
                           1.0f, 3, 0, curve_speed_pid_changed);
    add_value_float_format(&curve_speed_pid_page, "Ki", &g_curve_speed_pid.fKi,
                           0.1f, 3, 1, curve_speed_pid_changed);
    add_value_float_format(&curve_speed_pid_page, "MaxI", &g_curve_speed_pid.fMax_Iout,
                           100.0f, 5, 0, curve_speed_pid_changed);
    add_value_float_format(&curve_speed_pid_page, "MaxOut", &g_curve_speed_pid.fMax_Out,
                           100.0f, 5, 0, curve_speed_pid_changed);

    // ---- 环岛参数页：Cruise + 完整PD ----
    add_value(&roundabout_tune_page, "Cruise",
              &g_mc_roundabout_cruise_speed, 5, motion_params_changed);
    add_value_float_format(&roundabout_tune_page, "Kp",
                           &g_roundabout_steer_pid.fKp,
                           0.5f, 3, 1, motion_params_changed);
    add_value_float_format(&roundabout_tune_page, "Kd",
                           &g_roundabout_steer_pid.fKd,
                           0.5f, 3, 1, motion_params_changed);
    add_value_float_format(&roundabout_tune_page, "MaxOut",
                           &g_roundabout_steer_pid.fMax_Out,
                           100.0f, 5, 1, motion_params_changed);
    add_value(&roundabout_tune_page, "S3 Min",
              &g_roundabout_state3_min_y, 1, motion_params_changed);
    add_value(&roundabout_tune_page, "S3 Max",
              &g_roundabout_state3_max_y, 1, motion_params_changed);

    // ---- 环岛专属速度PI参数页：形式二独立子页，调节参数源 g_roundabout_speed_pid ----
    add_value_float_format(&roundabout_speed_pid_page, "Kp", &g_roundabout_speed_pid.fKp,
                           1.0f, 3, 0, roundabout_speed_pid_changed);
    add_value_float_format(&roundabout_speed_pid_page, "Ki", &g_roundabout_speed_pid.fKi,
                           0.1f, 3, 1, roundabout_speed_pid_changed);
    add_value_float_format(&roundabout_speed_pid_page, "MaxI", &g_roundabout_speed_pid.fMax_Iout,
                           100.0f, 5, 0, roundabout_speed_pid_changed);
    add_value_float_format(&roundabout_speed_pid_page, "MaxOut", &g_roundabout_speed_pid.fMax_Out,
                           100.0f, 5, 0, roundabout_speed_pid_changed);

    // ---- 起步速度PI参数页：形式二独立子页，调节参数源 g_launch_speed_pid ----
    add_value_float_format(&launch_speed_pid_page, "Kp", &g_launch_speed_pid.fKp,
                           1.0f, 3, 0, launch_pid_changed);
    add_value_float_format(&launch_speed_pid_page, "Ki", &g_launch_speed_pid.fKi,
                           0.1f, 3, 1, launch_pid_changed);
    add_value_float_format(&launch_speed_pid_page, "MaxI", &g_launch_speed_pid.fMax_Iout,
                           100.0f, 5, 0, launch_pid_changed);
    add_value_float_format(&launch_speed_pid_page, "MaxOut", &g_launch_speed_pid.fMax_Out,
                           100.0f, 5, 0, launch_pid_changed);

    // ---- 自动巡线页 ----
    add_switc(&auto_run_page, "Run",  &g_auto_run_switch, auto_run_operate);

    // ---- 数据页（动态刷新，显示控制状态） ----
    data_page.dymantic_page = 1;
    add_value(&data_page, "Deviation",  &disp_dev,  1, NULL);
    add_value_float_format(&data_page, "GyroZ",
                           &disp_gyro, 0.1f, 3, 2, NULL);
    add_value_float_format(&data_page, "PD_Output",
                           &disp_pd_output, 0.1f, 5, 1, NULL);
    add_value_float_format(&data_page, "GyroOut",
                           &disp_gyro_output, 0.1f, 5, 1, NULL);
    add_value_float_format(&data_page, "LockRow",
                           &disp_lock_row, 0.1f, 3, 1, NULL);
    add_value(&data_page, "L EncSpd", &disp_encoder_left_speed, 1, NULL);
    add_value(&data_page, "R EncSpd", &disp_encoder_right_speed, 1, NULL);
    add_text(&data_page, "Road", disp_road);
    add_value(&data_page, "Left Motor", &disp_motor_left, 1, NULL);
    add_value(&data_page, "Right Motor", &disp_motor_right, 1, NULL);

    // ---- 初始化菜单引擎 ----
    MenuInit(&main_page);
    my_key_init();
}
