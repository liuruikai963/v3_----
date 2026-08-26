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

#include "zf_driver_soft_iic.h"
#include "zf_device_config.h"

#include <string.h>
#include <stdio.h>

#define SD_PROFILE_MAGIC    0x4D435052u  // "MCPR"：运动控制参数记录
#define SD_PROFILE_VERSION  0x0007u      // v7: S弯可用窗口（no_s_start/no_s_end）。版本号不变，
                                          //     旧存档（仅有 no_s_seconds）兼容载入，缺失的 no_s_end 填 0
#define SD_PROFILE_HEADER_SIZE 12u
#define SD_PROFILE_STABLE_OFFSET 2u      // 稳定版使用倒数第2扇区
#define SD_PROFILE_FAST_OFFSET   3u      // 快速版使用倒数第3扇区
#define SD_PROFILE_OTHER_OFFSET  4u      // 其他版使用倒数第4扇区
#define SD_PROFILE_MAX_OFFSET    5u      // 极致版使用倒数第5扇区
#define SD_PROFILE_UART_BAUD     460800u // 参数串口发送波特率（与回放一致），上位机按此接收
#define MOTOR_TEST_SPEED    3000
#define STRINGIFY_VALUE_(x) #x
#define STRINGIFY_VALUE(x)  STRINGIFY_VALUE_(x)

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
    int16 inner_min_speed;
    uint8 track_threshold;
    uint8 reserved;
    float dev_lpf_alpha;
    float short_threshold;
    float curve_threshold;
    float straight_kp;
    float straight_kd;
    float straight_alpha;
    float straight_max_out;
    float short_kp;
    float short_kd;
    float short_alpha;
    float short_max_out;
    float curve_kp;
    float curve_kd;
    float curve_alpha;
    float curve_max_out;
    float brake_kp;
    float brake_kd;
    float brake_alpha;
    float brake_max_out;
    int16 s_curve_cruise;    // S弯道巡航速度（默认复用弯道，可独立调节）
    float s_curve_kp;
    float s_curve_kd;
    float s_curve_alpha;
    float s_curve_max_out;
    int16 long_straight_cruise;  // 长直道巡航速度（默认复用直道，可独立调节）
    float long_kp;
    float long_kd;
    float long_alpha;
    float long_max_out;
    int16 launch_speed;          // 起步加速速度（期间转向用直道PD）
    float launch_seconds;        // 起步加速持续时间（秒，0=关闭），发车等待1s后生效
    float no_s_start;          // S弯道可用窗口开始时刻（秒，含发车等待1s）
    float no_s_end;            // S弯道可用窗口结束时刻（秒）；start=0且end=0关闭S弯识别
    float force_curve_start;   // 强制弯道区间开始时刻（秒，0,0=关闭）
    float force_curve_end;     // 强制弯道区间结束时刻（秒），区间内全按弯道处理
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
struct page s_curve_tune_page = {0};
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
    if(p->inner_min_speed < -6000 || p->inner_min_speed > 7000) return 0;
    if(!sd_profile_float_valid(p->dev_lpf_alpha, 0.0f, 1.0f)) return 0;
    if(!sd_profile_float_valid(p->short_threshold, 0.0f, 69.0f)) return 0;
    if(!sd_profile_float_valid(p->curve_threshold, 0.0f, 69.0f)) return 0;

    if(!sd_profile_float_valid(p->straight_kp, 0.0f, 500.0f)
       || !sd_profile_float_valid(p->straight_kd, 0.0f, 500.0f)
       || !sd_profile_float_valid(p->straight_alpha, 0.0f, 1.0f)
       || !sd_profile_float_valid(p->straight_max_out, 0.0f, 10000.0f)) return 0;
    if(!sd_profile_float_valid(p->short_kp, 0.0f, 500.0f)
       || !sd_profile_float_valid(p->short_kd, 0.0f, 500.0f)
       || !sd_profile_float_valid(p->short_alpha, 0.0f, 1.0f)
       || !sd_profile_float_valid(p->short_max_out, 0.0f, 10000.0f)) return 0;
    if(!sd_profile_float_valid(p->curve_kp, 0.0f, 500.0f)
       || !sd_profile_float_valid(p->curve_kd, 0.0f, 500.0f)
       || !sd_profile_float_valid(p->curve_alpha, 0.0f, 1.0f)
       || !sd_profile_float_valid(p->curve_max_out, 0.0f, 10000.0f)) return 0;
    if(!sd_profile_float_valid(p->brake_kp, 0.0f, 500.0f)
       || !sd_profile_float_valid(p->brake_kd, 0.0f, 500.0f)
       || !sd_profile_float_valid(p->brake_alpha, 0.0f, 1.0f)
       || !sd_profile_float_valid(p->brake_max_out, 0.0f, 10000.0f)) return 0;
    if(p->s_curve_cruise < -3000 || p->s_curve_cruise > 10000) return 0;
    if(!sd_profile_float_valid(p->s_curve_kp, 0.0f, 500.0f)
       || !sd_profile_float_valid(p->s_curve_kd, 0.0f, 500.0f)
       || !sd_profile_float_valid(p->s_curve_alpha, 0.0f, 1.0f)
       || !sd_profile_float_valid(p->s_curve_max_out, 0.0f, 10000.0f)) return 0;
    if(p->long_straight_cruise < -3000 || p->long_straight_cruise > 10000) return 0;
    if(!sd_profile_float_valid(p->long_kp, 0.0f, 500.0f)
       || !sd_profile_float_valid(p->long_kd, 0.0f, 500.0f)
       || !sd_profile_float_valid(p->long_alpha, 0.0f, 1.0f)
       || !sd_profile_float_valid(p->long_max_out, 0.0f, 10000.0f)) return 0;
    if(p->launch_speed < -6000 || p->launch_speed > 10000) return 0;
    if(!sd_profile_float_valid(p->launch_seconds, 0.0f, 5.0f)) return 0;
    if(!sd_profile_float_valid(p->no_s_start, 0.0f, 25.0f)) return 0;
    if(!sd_profile_float_valid(p->no_s_end, 0.0f, 25.0f)) return 0;
    if(!sd_profile_float_valid(p->force_curve_start, 0.0f, 25.0f)) return 0;
    if(!sd_profile_float_valid(p->force_curve_end, 0.0f, 25.0f)) return 0;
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
    p->inner_min_speed = g_mc_inner_min_speed;
    p->track_threshold = g_mc_track_threshold;
    p->dev_lpf_alpha = g_mc_dev_lpf_alpha;
    p->short_threshold = (float)g_mc_short_row_threshold;
    p->curve_threshold = (float)g_mc_curve_row_threshold;
    p->straight_kp = g_straight_pd.fKp;
    p->straight_kd = g_straight_pd.fKd;
    p->straight_alpha = g_straight_pd.alpha;
    p->straight_max_out = g_straight_pd.fMax_Out;
    p->short_kp = g_short_pd.fKp;
    p->short_kd = g_short_pd.fKd;
    p->short_alpha = g_short_pd.alpha;
    p->short_max_out = g_short_pd.fMax_Out;
    p->curve_kp = g_curve_pd.fKp;
    p->curve_kd = g_curve_pd.fKd;
    p->curve_alpha = g_curve_pd.alpha;
    p->curve_max_out = g_curve_pd.fMax_Out;
    p->brake_kp = g_brake_pd.fKp;
    p->brake_kd = g_brake_pd.fKd;
    p->brake_alpha = g_brake_pd.alpha;
    p->brake_max_out = g_brake_pd.fMax_Out;
    p->s_curve_cruise = g_mc_s_curve_cruise_speed;
    p->s_curve_kp = g_s_curve_pd.fKp;
    p->s_curve_kd = g_s_curve_pd.fKd;
    p->s_curve_alpha = g_s_curve_pd.alpha;
    p->s_curve_max_out = g_s_curve_pd.fMax_Out;
    p->long_straight_cruise = g_mc_long_straight_cruise_speed;
    p->long_kp = g_long_pd.fKp;
    p->long_kd = g_long_pd.fKd;
    p->long_alpha = g_long_pd.alpha;
    p->long_max_out = g_long_pd.fMax_Out;
    p->launch_speed = g_mc_launch_speed;
    p->launch_seconds = g_mc_launch_seconds;
    p->no_s_start = g_mc_no_s_start;
    p->no_s_end = g_mc_no_s_end;
    p->force_curve_start = g_mc_force_curve_start;
    p->force_curve_end = g_mc_force_curve_end;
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
    g_mc_inner_min_speed = p->inner_min_speed;
    g_mc_track_threshold = p->track_threshold;
    g_mc_dev_lpf_alpha = p->dev_lpf_alpha;
    g_mc_short_row_threshold = (int16)p->short_threshold;
    g_mc_curve_row_threshold = (int16)p->curve_threshold;
    g_straight_pd.fKp = p->straight_kp;
    g_straight_pd.fKd = p->straight_kd;
    g_straight_pd.alpha = p->straight_alpha;
    g_straight_pd.fMax_Out = p->straight_max_out;
    g_short_pd.fKp = p->short_kp;
    g_short_pd.fKd = p->short_kd;
    g_short_pd.alpha = p->short_alpha;
    g_short_pd.fMax_Out = p->short_max_out;
    g_curve_pd.fKp = p->curve_kp;
    g_curve_pd.fKd = p->curve_kd;
    g_curve_pd.alpha = p->curve_alpha;
    g_curve_pd.fMax_Out = p->curve_max_out;
    g_brake_pd.fKp = p->brake_kp;
    g_brake_pd.fKd = p->brake_kd;
    g_brake_pd.alpha = p->brake_alpha;
    g_brake_pd.fMax_Out = p->brake_max_out;
    g_mc_s_curve_cruise_speed = p->s_curve_cruise;
    g_s_curve_pd.fKp = p->s_curve_kp;
    g_s_curve_pd.fKd = p->s_curve_kd;
    g_s_curve_pd.alpha = p->s_curve_alpha;
    g_s_curve_pd.fMax_Out = p->s_curve_max_out;
    g_mc_long_straight_cruise_speed = p->long_straight_cruise;
    g_long_pd.fKp = p->long_kp;
    g_long_pd.fKd = p->long_kd;
    g_long_pd.alpha = p->long_alpha;
    g_long_pd.fMax_Out = p->long_max_out;
    g_mc_launch_speed = p->launch_speed;
    g_mc_launch_seconds = p->launch_seconds;
    g_mc_no_s_start = p->no_s_start;
    g_mc_no_s_end = p->no_s_end;
    g_mc_force_curve_start = p->force_curve_start;
    g_mc_force_curve_end = p->force_curve_end;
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
        uart_printf(UART_3, "inner_min_speed=%d\r\n", loaded.inner_min_speed);
        uart_printf(UART_3, "track_threshold=%d\r\n", loaded.track_threshold);

        fmt_float2(tmp, loaded.dev_lpf_alpha);
        uart_printf(UART_3, "dev_lpf_alpha=%s\r\n", tmp);
        uart_printf(UART_3, "curve_row_threshold=%d\r\n", (int16)loaded.curve_threshold);
        uart_printf(UART_3, "short_row_threshold=%d\r\n", (int16)loaded.short_threshold);
        fmt_float2(tmp, loaded.straight_kp);
        uart_printf(UART_3, "straight_kp=%s\r\n", tmp);
        fmt_float2(tmp, loaded.straight_kd);
        uart_printf(UART_3, "straight_kd=%s\r\n", tmp);
        fmt_float2(tmp, loaded.straight_alpha);
        uart_printf(UART_3, "straight_alpha=%s\r\n", tmp);
        fmt_float2(tmp, loaded.straight_max_out);
        uart_printf(UART_3, "straight_max_out=%s\r\n", tmp);
        fmt_float2(tmp, loaded.short_kp);
        uart_printf(UART_3, "short_kp=%s\r\n", tmp);
        fmt_float2(tmp, loaded.short_kd);
        uart_printf(UART_3, "short_kd=%s\r\n", tmp);
        fmt_float2(tmp, loaded.short_alpha);
        uart_printf(UART_3, "short_alpha=%s\r\n", tmp);
        fmt_float2(tmp, loaded.short_max_out);
        uart_printf(UART_3, "short_max_out=%s\r\n", tmp);
        fmt_float2(tmp, loaded.curve_kp);
        uart_printf(UART_3, "curve_kp=%s\r\n", tmp);
        fmt_float2(tmp, loaded.curve_kd);
        uart_printf(UART_3, "curve_kd=%s\r\n", tmp);
        fmt_float2(tmp, loaded.curve_alpha);
        uart_printf(UART_3, "curve_alpha=%s\r\n", tmp);
        fmt_float2(tmp, loaded.curve_max_out);
        uart_printf(UART_3, "curve_max_out=%s\r\n", tmp);
        fmt_float2(tmp, loaded.brake_kp);
        uart_printf(UART_3, "brake_kp=%s\r\n", tmp);
        fmt_float2(tmp, loaded.brake_kd);
        uart_printf(UART_3, "brake_kd=%s\r\n", tmp);
        fmt_float2(tmp, loaded.brake_alpha);
        uart_printf(UART_3, "brake_alpha=%s\r\n", tmp);
        fmt_float2(tmp, loaded.brake_max_out);
        uart_printf(UART_3, "brake_max_out=%s\r\n", tmp);
        uart_printf(UART_3, "s_curve_cruise=%d\r\n", loaded.s_curve_cruise);
        fmt_float2(tmp, loaded.s_curve_kp);
        uart_printf(UART_3, "s_curve_kp=%s\r\n", tmp);
        fmt_float2(tmp, loaded.s_curve_kd);
        uart_printf(UART_3, "s_curve_kd=%s\r\n", tmp);
        fmt_float2(tmp, loaded.s_curve_alpha);
        uart_printf(UART_3, "s_curve_alpha=%s\r\n", tmp);
        fmt_float2(tmp, loaded.s_curve_max_out);
        uart_printf(UART_3, "s_curve_max_out=%s\r\n", tmp);
        uart_printf(UART_3, "long_straight_cruise=%d\r\n", loaded.long_straight_cruise);
        fmt_float2(tmp, loaded.long_kp);
        uart_printf(UART_3, "long_kp=%s\r\n", tmp);
        fmt_float2(tmp, loaded.long_kd);
        uart_printf(UART_3, "long_kd=%s\r\n", tmp);
        fmt_float2(tmp, loaded.long_alpha);
        uart_printf(UART_3, "long_alpha=%s\r\n", tmp);
        fmt_float2(tmp, loaded.long_max_out);
        uart_printf(UART_3, "long_max_out=%s\r\n", tmp);
        uart_printf(UART_3, "launch_speed=%d\r\n", loaded.launch_speed);
        fmt_float2(tmp, loaded.launch_seconds);
        uart_printf(UART_3, "launch_seconds=%s\r\n", tmp);
        fmt_float2(tmp, loaded.no_s_start);
        uart_printf(UART_3, "no_s_start=%s\r\n", tmp);
        fmt_float2(tmp, loaded.no_s_end);
        uart_printf(UART_3, "no_s_end=%s\r\n", tmp);
        fmt_float2(tmp, loaded.force_curve_start);
        uart_printf(UART_3, "force_curve_start=%s\r\n", tmp);
        fmt_float2(tmp, loaded.force_curve_end);
        uart_printf(UART_3, "force_curve_end=%s\r\n", tmp);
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
    disp_lock_row = status.lock_row;
    if (status.cross_active)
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
        }

        IWDG_ReloadCounter();
    }

    MotionControl_SetMode(MC_MODE_IDLE);
    MenuRender(1);
}

/* ======================== 摄像头初始化诊断页面 ======================== */
/* 进入页面时重新执行分步硬件检测：SCCB(IIC) 配置口 → UART5 配置口 → DVP 数据口。
 * 用于定位摄像头初始化失败时的硬件故障点（供电 / 配置线 / 数据线）。 */

extern void mt9v03x_dvp_handler(void);            /* dvp.c 中定义，头文件未声明 */

static volatile uint8  cam_diag_uart_rx[16];       /* UART5 配置口应答缓存 */
static volatile uint16 cam_diag_uart_rx_cnt = 0;

/* UART5 接收回调：由 set_camera_type 注册，isr.c 的 UART5 中断会调用它 */
static void cam_diag_uart_callback(void)
{
    uint8 data;
    if(uart_query_byte(MT9V03X_COF_UART, &data))
    {
        if(cam_diag_uart_rx_cnt < 16u)
        {
            cam_diag_uart_rx[cam_diag_uart_rx_cnt++] = data;
        }
    }
}

/* 分步 1：SCCB(IIC) 配置口检测（SCL=D2, SDA=C12），返回 1=检测到摄像头 */
static uint8 cam_diag_sccb_check(void)
{
    uint8 ok = 0;
    soft_iic_info_struct iic;

    soft_iic_init(&iic, 0, MT9V03X_COF_IIC_DELAY,
                  MT9V03X_COF_IIC_SCL, MT9V03X_COF_IIC_SDA);
    IWDG_ReloadCounter();
    ok = (mt9v03x_sccb_check_id(&iic) == 0);
    IWDG_ReloadCounter();
    return ok;
}

/* 分步 2：UART5 配置口检测（9600），模仿库 mt9v03x_uart_check_id 的应答判定：
 * 发 0xFF + A5/EF/00/00 后等 3 字节应答，应答第 3 字节为 0x01 或 0x02 视为成功。 */
static uint8 cam_diag_uart_check(void)
{
    uint8  cmd[4];
    uint8  ok = 0;
    uint16 timeout = 0;

    cam_diag_uart_rx_cnt = 0;

    uart_rx_interrupt(MT9V03X_COF_UART, 0);
    uart_init(MT9V03X_COF_UART, MT9V03X_COF_BAUR,
              MT9V03X_COF_UART_RX, MT9V03X_COF_UART_TX);
    set_camera_type(CAMERA_GRAYSCALE, cam_diag_uart_callback, mt9v03x_dvp_handler);
    uart_rx_interrupt(MT9V03X_COF_UART, 1);
    IWDG_ReloadCounter();

    uart_write_byte(MT9V03X_COF_UART, 0xFF);
    cmd[0] = 0xA5;
    cmd[1] = MT9V03X_COLOR_GET_WHO_AM_I;
    cmd[2] = 0;
    cmd[3] = 0;
    uart_write_buffer(MT9V03X_COF_UART, cmd, 4);

    while(timeout++ < 300u)      /* 最多等 300ms，期间喂狗 */
    {
        if(cam_diag_uart_rx_cnt >= 3u)
        {
            ok = (cam_diag_uart_rx[2] == 0x01 || cam_diag_uart_rx[2] == 0x02);
            break;
        }
        system_delay_ms(1);
        IWDG_ReloadCounter();
    }
    IWDG_ReloadCounter();

    uart_rx_interrupt(MT9V03X_COF_UART, 0);
    return ok;
}

/* 分步 3：DVP 数据口检测——配置口已通时初始化 DVP，500ms 内等一帧图像中断 */
static uint8 cam_diag_dvp_check(void)
{
    uint8  ok = 0;
    uint16 wait = 0;

    dvp_gpio_init(MT9V03X_D0_PIN, MT9V03X_D1_PIN, MT9V03X_D2_PIN, MT9V03X_D3_PIN,
                  MT9V03X_D4_PIN, MT9V03X_D5_PIN, MT9V03X_D6_PIN, MT9V03X_D7_PIN,
                  MT9V03X_PCLK_PIN, MT9V03X_VSY_PIN, MT9V03X_HERF_PIN);
    dvp_camera_init((uint32 *)&mt9v03x_image[0], (uint32 *)&mt9v03x_image[0],
                    MT9V03X_W * MT9V03X_H, MT9V03X_H);

    mt9v03x_finish_flag = 0;
    while(wait++ < 500u)         /* 最多等 500ms，期间喂狗 */
    {
        if(mt9v03x_finish_flag)
        {
            ok = 1;
            break;
        }
        system_delay_ms(1);
        IWDG_ReloadCounter();
    }
    IWDG_ReloadCounter();
    return ok;
}

/* 摄像头初始化诊断页面：进入时重新分步检测，显示每步结果与排查建议 */
static void camera_diag_page(void)
{
    uint8 sccb_ok = 0;
    uint8 uart_ok = 0;
    uint8 dvp_ok  = 0;
    uint8 cfg_ok  = 0;

    MotionControl_SetMode(MC_MODE_IDLE);

    oled_clear();
    oled_show_string(0, 0, "CAM DIAG");
    oled_show_string(0, 7, "K6: Exit");
    IWDG_ReloadCounter();

    /* Step1: SCCB(IIC) 配置口 */
    sccb_ok = cam_diag_sccb_check();
    oled_show_string(0, 1, sccb_ok ? "1 SCCB(IIC): OK " : "1 SCCB(IIC): FAIL");
    IWDG_ReloadCounter();

    /* Step2: UART5 配置口（SCCB 失败才测） */
    if(!sccb_ok)
    {
        uart_ok = cam_diag_uart_check();
        oled_show_string(0, 2, uart_ok ? "2 UART(9600): OK " : "2 UART(9600): FAIL");
    }
    else
    {
        oled_show_string(0, 2, "2 UART(9600): SKIP");
    }
    IWDG_ReloadCounter();

    /* Step3: DVP 数据口（配置口任一成功才测） */
    cfg_ok = (sccb_ok || uart_ok);
    if(cfg_ok)
    {
        dvp_ok = cam_diag_dvp_check();
        oled_show_string(0, 3, dvp_ok ? "3 DVP DATA: OK  " : "3 DVP DATA: NO FRAME");
    }
    else
    {
        oled_show_string(0, 3, "3 DVP DATA: SKIP ");
    }
    IWDG_ReloadCounter();

    /* 排查建议 */
    if(cfg_ok && dvp_ok)
    {
        oled_show_string(0, 4, "CAM OK");
    }
    else if(!cfg_ok)
    {
        oled_show_string(0, 4, "CFG NO RESP:");
        oled_show_string(0, 5, "D2/C12 line, 5V/GND");
        oled_show_string(0, 6, "or module damaged");
    }
    else
    {
        oled_show_string(0, 4, "CFG OK NO IMG:");
        oled_show_string(0, 5, "D0-D7, PCLK, VSYNC");
        oled_show_string(0, 6, "HSYNC wire check");
    }

    while(1)
    {
        if(key_scan() == 6)
            break;
        IWDG_ReloadCounter();
    }

    /* 退出：关闭摄像头配置口中断并恢复无摄像头状态 */
    uart_rx_interrupt(MT9V03X_COF_UART, 0);
    set_camera_type(NO_CAMERE, NULL, NULL);
    debug_init();
    MenuRender(1);
}

void motor_test_page(void)
{
    // 菜单选择模式：K1/K2 上下移动光标选中项，K5 确定执行，K6 退出。
    // 不再用按键一一对应电机动作，避免接错线/记错键。
    static const char * const opts[] = {
        "LEFT FWD",     // 0 左电机正转
        "LEFT REV",     // 1 左电机反转
        "RIGHT FWD",    // 2 右电机正转
        "RIGHT REV",    // 3 右电机反转
        "BOTH FWD",     // 4 左右同时正转
        "BOTH REV",     // 5 左右同时反转
        "ALL STOP"      // 6 全部停止
    };
    static const int16 act[7][2] = {
        {  MOTOR_TEST_SPEED,  0                 },  // 左电机正转
        { -MOTOR_TEST_SPEED,  0                 },  // 左电机反转
        {  0,                 MOTOR_TEST_SPEED  },  // 右电机正转
        {  0,                -MOTOR_TEST_SPEED  },  // 右电机反转
        {  MOTOR_TEST_SPEED,  MOTOR_TEST_SPEED  },  // 左右同时正转
        { -MOTOR_TEST_SPEED, -MOTOR_TEST_SPEED  },  // 左右同时反转
        {  0,                 0                 }   // 全部停止
    };
    uint8 sel = 0;                      // 当前选中项 0~6
    char buf[17];

    // 进入后暂停巡线和转向环；每次只测一个电机，方向与接线更容易确认。
    MotionControl_SetMode(MC_MODE_MOTOR_TEST);
    oled_clear();
    oled_show_string(0, 0, "Motor Test " STRINGIFY_VALUE(MOTOR_TEST_SPEED));

    while(1)
    {
        char key = key_scan();
        if(key == 1 && sel > 0) {
            sel--;                                  // K1 上移
        } else if(key == 2 && sel < 6) {
            sel++;                                  // K2 下移
        } else if(key == 5) {
            MotionControl_SetMotorTest(act[sel][0], act[sel][1]);
        } else if(key == 6)
        {
            break;
        }

        // 重绘选项列表：光标 ">" 指向当前选中项
        for(uint8 i = 0; i < 7; i++)
        {
            snprintf(buf, sizeof(buf), "%c %-10s", (i == sel) ? '>' : ' ', opts[i]);
            oled_show_string(0, 1 + i, buf);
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

// ======================== 菜单初始化 ========================

void menu_demo_init(void)
{
    // ---- 首页 ----
    add_subpage(&main_page, " Speed Tune",    &speed_page);
    add_subpage(&main_page, " Drive Tune",    &drive_tune_page);
    add_subpage(&main_page, " Data",         &data_page);
    add_func(&main_page,  " Motor Test",     motor_test_page);
    add_func(&main_page,  " Track Test",     track_test_page);
    add_func(&main_page,  " Auto Run",       auto_run_camera_preview);
    add_func(&main_page,  " CAM Diag",      camera_diag_page);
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

    // ---- 速度与寻线参数页（共9项，不产生滚动） ----
    add_value(&speed_page, "AimRow", &g_mc_aim_row, 1, motion_params_changed);
    add_value(&speed_page, "DeadZone", &g_mc_steer_deadzone, 1, motion_params_changed);
    add_value_uint8(&speed_page, "TrackTH", &g_mc_track_threshold, 1, motion_params_changed);
    add_value(&speed_page, "RunTime", &g_mc_auto_run_timeout, 1, motion_params_changed);
    add_value_float_format(&speed_page, "DevAlpha", &g_mc_dev_lpf_alpha,
                           0.05f, 1, 2, motion_params_changed);
    add_value(&speed_page, "LaunchSpeed", &g_mc_launch_speed, 100, motion_params_changed);
    add_value_float_format(&speed_page, "LaunchTime", &g_mc_launch_seconds,
                           0.05f, 1, 2, motion_params_changed);
    add_value_float_format(&speed_page, "NoSStart", &g_mc_no_s_start,
                           0.1f, 2, 1, motion_params_changed);
    add_value_float_format(&speed_page, "NoSEnd", &g_mc_no_s_end,
                           0.1f, 2, 1, motion_params_changed);
    add_value_float_format(&speed_page, "CrvStart", &g_mc_force_curve_start,
                           0.1f, 2, 1, motion_params_changed);
    add_value_float_format(&speed_page, "CrvEnd", &g_mc_force_curve_end,
                           0.1f, 2, 1, motion_params_changed);
    add_func(&speed_page, " [Save Flash]", mc_param_save_callback);

    // ---- 驱动调参总页（共10项，可滚动；子页顺序与 config.c 一致：直道→长直道→大减速→小减速→弯道） ----
    add_subpage(&drive_tune_page, " Straight", &straight_tune_page);
    add_subpage(&drive_tune_page, " L-Straight", &long_straight_tune_page);
    add_subpage(&drive_tune_page, " Brake", &brake_tune_page);
    add_subpage(&drive_tune_page, " Short", &short_tune_page);
    add_subpage(&drive_tune_page, " Curve", &curve_tune_page);
    add_subpage(&drive_tune_page, " S-Curve", &s_curve_tune_page);
    add_value(&drive_tune_page, "CurveRow", &g_mc_curve_row_threshold, 1, motion_params_changed);
    add_value(&drive_tune_page, "ShortRow", &g_mc_short_row_threshold, 1, motion_params_changed);
    add_value(&drive_tune_page, "GyroKd",
              &g_mc_gyro_kd, 1, motion_params_changed);
    add_value(&drive_tune_page, "InnerMin",
              &g_mc_inner_min_speed, 50, motion_params_changed);
    add_func(&drive_tune_page, " [Save Flash]", mc_param_save_callback);

    // ---- 直道参数页：Cruise + 完整PD（共5项） ----
    add_value(&straight_tune_page, "Cruise",
              &g_mc_straight_cruise_speed, 100, motion_params_changed);
    add_value_float_format(&straight_tune_page, "Kp",
                           &g_straight_pd.fKp,
                           0.5f, 3, 1, motion_params_changed);
    add_value_float_format(&straight_tune_page, "Kd",
                           &g_straight_pd.fKd,
                           0.5f, 3, 1, motion_params_changed);
    add_value_float_format(&straight_tune_page, "Alpha",
                           &g_straight_pd.alpha,
                           0.05f, 1, 2, motion_params_changed);
    add_value_float_format(&straight_tune_page, "MaxOut",
                           &g_straight_pd.fMax_Out,
                           100.0f, 5, 1, motion_params_changed);

    // ---- 长直道参数页：Cruise + 完整PD（共5项，默认复用直道，可独立调节） ----
    add_value(&long_straight_tune_page, "Cruise",
              &g_mc_long_straight_cruise_speed, 100, motion_params_changed);
    add_value_float_format(&long_straight_tune_page, "Kp",
                           &g_long_pd.fKp,
                           0.5f, 3, 1, motion_params_changed);
    add_value_float_format(&long_straight_tune_page, "Kd",
                           &g_long_pd.fKd,
                           0.5f, 3, 1, motion_params_changed);
    add_value_float_format(&long_straight_tune_page, "Alpha",
                           &g_long_pd.alpha,
                           0.05f, 1, 2, motion_params_changed);
    add_value_float_format(&long_straight_tune_page, "MaxOut",
                           &g_long_pd.fMax_Out,
                           100.0f, 5, 1, motion_params_changed);

    // ---- 短直道参数页：Cruise + 完整PD（共5项，暂同直道） ----
    add_value(&short_tune_page, "Cruise",
              &g_mc_short_cruise_speed, 100, motion_params_changed);
    add_value_float_format(&short_tune_page, "Kp",
                           &g_short_pd.fKp,
                           0.5f, 3, 1, motion_params_changed);
    add_value_float_format(&short_tune_page, "Kd",
                           &g_short_pd.fKd,
                           0.5f, 3, 1, motion_params_changed);
    add_value_float_format(&short_tune_page, "Alpha",
                           &g_short_pd.alpha,
                           0.05f, 1, 2, motion_params_changed);
    add_value_float_format(&short_tune_page, "MaxOut",
                           &g_short_pd.fMax_Out,
                           100.0f, 5, 1, motion_params_changed);

    // ---- 弯道参数页：Cruise + 完整PD（共5项） ----
    add_value(&curve_tune_page, "Cruise",
              &g_mc_curve_cruise_speed, 100, motion_params_changed);
    add_value_float_format(&curve_tune_page, "Kp",
                           &g_curve_pd.fKp,
                           0.5f, 3, 1, motion_params_changed);
    add_value_float_format(&curve_tune_page, "Kd",
                           &g_curve_pd.fKd,
                           0.5f, 3, 1, motion_params_changed);
    add_value_float_format(&curve_tune_page, "Alpha",
                           &g_curve_pd.alpha,
                           0.05f, 1, 2, motion_params_changed);
    add_value_float_format(&curve_tune_page, "MaxOut",
                           &g_curve_pd.fMax_Out,
                           100.0f, 5, 1, motion_params_changed);

    // ---- 大减速参数页：Cruise + 完整PD（共5项） ----
    add_value(&brake_tune_page, "Cruise",
              &g_mc_brake_cruise_speed, 100, motion_params_changed);
    add_value_float_format(&brake_tune_page, "Kp",
                           &g_brake_pd.fKp,
                           0.5f, 3, 1, motion_params_changed);
    add_value_float_format(&brake_tune_page, "Kd",
                           &g_brake_pd.fKd,
                           0.5f, 3, 1, motion_params_changed);
    add_value_float_format(&brake_tune_page, "Alpha",
                           &g_brake_pd.alpha,
                           0.05f, 1, 2, motion_params_changed);
    add_value_float_format(&brake_tune_page, "MaxOut",
                           &g_brake_pd.fMax_Out,
                           100.0f, 5, 1, motion_params_changed);

    // ---- S弯道参数页：Cruise + 完整PD（共5项，默认复用弯道，可独立调节） ----
    add_value(&s_curve_tune_page, "Cruise",
              &g_mc_s_curve_cruise_speed, 100, motion_params_changed);
    add_value_float_format(&s_curve_tune_page, "Kp",
                           &g_s_curve_pd.fKp,
                           0.5f, 3, 1, motion_params_changed);
    add_value_float_format(&s_curve_tune_page, "Kd",
                           &g_s_curve_pd.fKd,
                           0.5f, 3, 1, motion_params_changed);
    add_value_float_format(&s_curve_tune_page, "Alpha",
                           &g_s_curve_pd.alpha,
                           0.05f, 1, 2, motion_params_changed);
    add_value_float_format(&s_curve_tune_page, "MaxOut",
                           &g_s_curve_pd.fMax_Out,
                           100.0f, 5, 1, motion_params_changed);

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
    add_text(&data_page, "Road", disp_road);
    add_value(&data_page, "Left Motor", &disp_motor_left, 1, NULL);
    add_value(&data_page, "Right Motor", &disp_motor_right, 1, NULL);

    // ---- 初始化菜单引擎 ----
    MenuInit(&main_page);
    my_key_init();
}
