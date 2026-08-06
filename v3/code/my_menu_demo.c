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

#include <string.h>
#include <stdio.h>

#define DEMO_SD_MAGIC       0x53444445u
#define SD_PROFILE_MAGIC    0x4D435052u  // "MCPR"：运动控制参数记录
#define SD_PROFILE_VERSION  0x0002u      // v2: 新增 inner_min_speed；旧存档因版本不匹配不再加载，需重新保存
#define SD_PROFILE_HEADER_SIZE 12u
#define SD_PROFILE_STABLE_OFFSET 2u      // 稳定版使用倒数第2扇区
#define SD_PROFILE_FAST_OFFSET   3u      // 快速版使用倒数第3扇区
#define SD_PROFILE_OTHER_OFFSET  4u      // 其他版使用倒数第4扇区
#define SD_PROFILE_MAX_OFFSET    5u      // 极致版使用倒数第5扇区
#define SD_PROFILE_UART_BAUD     460800u // 参数串口发送波特率（与回放一致），上位机按此接收
#define UART_RX_TEST_BAUD        460800u // 仅 UART RX Test 使用，不影响 SD 回放/参数发送
#define MOTOR_TEST_SPEED    1500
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
} SDProfilePayload;

_Static_assert(SD_PROFILE_HEADER_SIZE + sizeof(SDProfilePayload) <= SD_BLOCK_SIZE,
               "SD profile record exceeds one sector");

// ======================== 菜单页面定义 ========================
struct page main_page    = {0};
struct page speed_page   = {0};
struct page drive_tune_page = {0};
struct page straight_tune_page = {0};
struct page short_tune_page = {0};
struct page curve_tune_page = {0};
struct page data_page    = {0};
struct page test_page    = {0};
struct page auto_run_page = {0};
struct page sd_card_page = {0};
struct page sd_stable_page = {0};
struct page sd_fast_page = {0};
struct page sd_other_page = {0};
struct page sd_max_page = {0};
struct page record_run_page = {0};

// ======================== SD 卡保存变量 ========================
int16 demo = 0;
int16 g_auto_run_switch = 0;
int16 g_record_run_switch = 0;
uint8 demo_sd_ready = 0;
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
    if(p->straight_cruise < 0 || p->straight_cruise > 10000) return 0;
    if(p->curve_cruise < 0 || p->curve_cruise > 10000) return 0;
    if(p->short_cruise < 0 || p->short_cruise > 10000) return 0;
    if(p->aim_row < 1 || p->aim_row > MC_IMAGE_H) return 0;
    if(p->steer_deadzone < 0 || p->steer_deadzone > 20) return 0;
    if(p->auto_run_timeout < 1 || p->auto_run_timeout > 120) return 0;
    if(p->gyro_kd < 0 || p->gyro_kd > 30) return 0;
    if(p->inner_min_speed < -5000 || p->inner_min_speed > 7000) return 0;
    if(!sd_profile_float_valid(p->dev_lpf_alpha, 0.0f, 1.0f)) return 0;
    if(!sd_profile_float_valid(p->short_threshold, 0.0f, 5.0f)) return 0;
    if(!sd_profile_float_valid(p->curve_threshold, 0.0f, 5.0f)) return 0;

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
    return 1;
}

static void sd_profile_capture(SDProfilePayload *p)
{
    memset(p, 0, sizeof(*p));
    p->straight_cruise = g_mc_straight_cruise_speed;
    p->curve_cruise = g_mc_curve_cruise_speed;
    p->short_cruise = g_mc_short_cruise_speed;
    p->aim_row = g_mc_aim_row;
    p->steer_deadzone = g_mc_steer_deadzone;
    p->auto_run_timeout = g_mc_auto_run_timeout;
    p->gyro_kd = g_mc_gyro_kd;
    p->inner_min_speed = g_mc_inner_min_speed;
    p->track_threshold = g_mc_track_threshold;
    p->dev_lpf_alpha = g_mc_dev_lpf_alpha;
    p->short_threshold = g_mc_short_threshold;
    p->curve_threshold = g_mc_curve_threshold;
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
}

static void sd_profile_apply(const SDProfilePayload *p)
{
    // 只有整条记录全部校验通过后才调用，保证失败时当前参数完全不变。
    g_mc_straight_cruise_speed = p->straight_cruise;
    g_mc_curve_cruise_speed = p->curve_cruise;
    g_mc_short_cruise_speed = p->short_cruise;
    g_mc_aim_row = p->aim_row;
    g_mc_steer_deadzone = p->steer_deadzone;
    g_mc_auto_run_timeout = p->auto_run_timeout;
    g_mc_gyro_kd = p->gyro_kd;
    g_mc_inner_min_speed = p->inner_min_speed;
    g_mc_track_threshold = p->track_threshold;
    g_mc_dev_lpf_alpha = p->dev_lpf_alpha;
    g_mc_short_threshold = p->short_threshold;
    g_mc_curve_threshold = p->curve_threshold;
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

    // 新增参数后版本或长度不一致，旧记录直接读取失败。
    if(magic != SD_PROFILE_MAGIC
       || version != SD_PROFILE_VERSION
       || payload_length != sizeof(*payload)
       || SD_PROFILE_HEADER_SIZE + payload_length > SD_BLOCK_SIZE) return 0;

    memcpy(payload, &demo_sd_buf[SD_PROFILE_HEADER_SIZE], sizeof(*payload));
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
    sd_profile_show_result("Max", "Load", sd_profile_load(SD_PROFILE_MAX));
}

static void sd_max_save(void)
{
    sd_profile_show_result("Max", "Save", sd_profile_save(SD_PROFILE_MAX));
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
        uart_printf(UART_3, "aim_row=%d\r\n", loaded.aim_row);
        uart_printf(UART_3, "steer_deadzone=%d\r\n", loaded.steer_deadzone);
        uart_printf(UART_3, "auto_run_timeout=%d\r\n", loaded.auto_run_timeout);
        uart_printf(UART_3, "gyro_kd=%d\r\n", loaded.gyro_kd);
        uart_printf(UART_3, "inner_min_speed=%d\r\n", loaded.inner_min_speed);
        uart_printf(UART_3, "track_threshold=%d\r\n", loaded.track_threshold);

        fmt_float2(tmp, loaded.dev_lpf_alpha);
        uart_printf(UART_3, "dev_lpf_alpha=%s\r\n", tmp);
        fmt_float2(tmp, loaded.short_threshold);
        uart_printf(UART_3, "short_threshold=%s\r\n", tmp);
        fmt_float2(tmp, loaded.curve_threshold);
        uart_printf(UART_3, "curve_threshold=%s\r\n", tmp);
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
    sd_profile_show_result("Max", "Send", sd_profile_send(SD_PROFILE_MAX, "max data"));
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
float disp_slope = 0.0f;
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
    disp_slope = status.slope;
    if (status.cross_active)
        strcpy(disp_road, "CROSS ");
    else if (status.road_type == MC_ROAD_CURVE)
        strcpy(disp_road, "CURVE ");
    else if (status.road_type == MC_ROAD_SHORT_STRAIGHT)
        strcpy(disp_road, "SHORT ");
    else
        strcpy(disp_road, "STR   ");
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

// 将 demo 保存到 SD 卡最后一个扇区，掉电不丢失
void demo_save_to_sd(void)
{
    uint32 sector;

    if(!demo_sd_ready)
    {
        return;
    }

    sector = sd_get_block_count() - 1;

    demo_sd_buf[0] = (uint8)(DEMO_SD_MAGIC >> 24);
    demo_sd_buf[1] = (uint8)(DEMO_SD_MAGIC >> 16);
    demo_sd_buf[2] = (uint8)(DEMO_SD_MAGIC >> 8);
    demo_sd_buf[3] = (uint8)(DEMO_SD_MAGIC);
    demo_sd_buf[4] = (uint8)((uint16)demo >> 8);
    demo_sd_buf[5] = (uint8)((uint16)demo);

    IWDG_ReloadCounter();
    sd_write_sector(demo_sd_buf, sector, 1);
    IWDG_ReloadCounter();
}

// 上电从 SD 卡最后一个扇区加载 demo，失败则默认 0
void demo_load_from_sd(void)
{
    uint32 magic;
    uint32 sector = sd_get_block_count() - 1;

    demo_sd_ready = 1;

    if(sd_read_sector(demo_sd_buf, sector, 1) != 0)
    {
        demo = 0;
        return;
    }

    magic = ((uint32)demo_sd_buf[0] << 24)
          | ((uint32)demo_sd_buf[1] << 16)
          | ((uint32)demo_sd_buf[2] << 8)
          | ((uint32)demo_sd_buf[3]);

    if(magic == DEMO_SD_MAGIC)
    {
        demo = (int16)(((uint16)demo_sd_buf[4] << 8) | demo_sd_buf[5]);
    }
    else
    {
        demo = 0;
        demo_save_to_sd();
    }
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

/* UART3 B11 接收测试：460800，用于确认电脑 TX -> MCU RX 的回传链路是否正常。 */
static void uart_rx_test_page(void)
{
    uint8 data;
    char line[20];

    MotionControl_SetMode(MC_MODE_IDLE);
    uart_rx_interrupt(UART_3, 0);
    uart_init(UART_3, UART_RX_TEST_BAUD,
              UART3_MAP0_TX_B10, UART3_MAP0_RX_B11);

    oled_clear();
    oled_show_string(0, 0, "RX Test 460800");
    oled_show_string(0, 2, "Send digit 0-9");
    oled_show_string(0, 6, "K6: Exit");

    while(1)
    {
        if(key_scan() == 6)
            break;

        if(uart_query_byte(UART_3, &data))
        {
            /* 串口助手通常发 ASCII '0'~'9'；也兼容直接发 0~9 原始字节。 */
            if((data >= (uint8)'0' && data <= (uint8)'9') || data <= 9u)
            {
                uint8 digit = (data >= (uint8)'0') ? (uint8)(data - (uint8)'0') : data;
                snprintf(line, sizeof(line), "RX: %u", (unsigned int)digit);
                oled_show_string(0, 4, "                ");
                oled_show_string(0, 4, line);
            }
            else
            {
                snprintf(line, sizeof(line), "ERROR: %02X", (unsigned int)data);
                oled_show_string(0, 4, "                ");
                oled_show_string(0, 4, line);
            }
        }

        IWDG_ReloadCounter();
    }

    debug_init();
    MenuRender(1);
}

void motor_test_page(void)
{
    // 进入后暂停巡线和转向环；每次只测一个电机，方向与接线更容易确认。
    MotionControl_SetMode(MC_MODE_MOTOR_TEST);
    oled_clear();
    oled_show_string(0, 0, "Motor Test " STRINGIFY_VALUE(MOTOR_TEST_SPEED));
    oled_show_string(0, 3, "ALL STOP");

    while(1)
    {
        char key = key_scan();
        if(key == 1) {
            MotionControl_SetMotorTest(MOTOR_TEST_SPEED, 0);  // 左电机正转：D1
            oled_show_string(0, 3, "LEFT FWD  " STRINGIFY_VALUE(MOTOR_TEST_SPEED) "%");
        } else if(key == 2) {
            MotionControl_SetMotorTest(-MOTOR_TEST_SPEED, 0); // 左电机反转：D3
            oled_show_string(0, 3, "LEFT REV  " STRINGIFY_VALUE(MOTOR_TEST_SPEED) "%");
        } else if(key == 3) {
            MotionControl_SetMotorTest(0, MOTOR_TEST_SPEED);  // 右电机正转：D7
            oled_show_string(0, 3, "RIGHT FWD " STRINGIFY_VALUE(MOTOR_TEST_SPEED) "%");
        } else if(key == 4) {
            MotionControl_SetMotorTest(0, -MOTOR_TEST_SPEED); // 右电机反转：D5
            oled_show_string(0, 3, "RIGHT REV " STRINGIFY_VALUE(MOTOR_TEST_SPEED) "%");
        } else if(key == 5) {
            MotionControl_SetMotorTest(0, 0);
            oled_show_string(0, 3, "ALL STOP       ");
        } else if(key == 6)
        {
            break;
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
    //add_subpage(&main_page, " test",         &test_page);   // 暂不使用
    add_func(&main_page,  " Motor Test",     motor_test_page);
    add_func(&main_page,  " Track Test",     track_test_page);
    add_func(&main_page,  " Auto Run",       auto_run_camera_preview);
    add_func(&main_page,  " UART RX Test",   uart_rx_test_page);
    add_subpage(&main_page, " SD Card",      &sd_card_page);

    // ---- SD参数版本：稳定/快速/极致各自可读取或覆盖保存 ----
    add_subpage(&sd_card_page, " Stable", &sd_stable_page);
    add_subpage(&sd_card_page, " Fast", &sd_fast_page);
    add_subpage(&sd_card_page, " Max", &sd_max_page);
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

    // ---- 速度与寻线参数页（共6项，不产生滚动） ----
    add_value(&speed_page, "AimRow", &g_mc_aim_row, 1, motion_params_changed);
    add_value(&speed_page, "DeadZone", &g_mc_steer_deadzone, 1, motion_params_changed);
    add_value_uint8(&speed_page, "TrackTH", &g_mc_track_threshold, 1, motion_params_changed);
    add_value(&speed_page, "RunTime", &g_mc_auto_run_timeout, 1, motion_params_changed);
    add_value_float_format(&speed_page, "DevAlpha", &g_mc_dev_lpf_alpha,
                           0.05f, 1, 2, motion_params_changed);
    add_func(&speed_page, " [Save Flash]", mc_param_save_callback);

    // ---- 驱动调参总页（共8项，正好占满8行） ----
    add_subpage(&drive_tune_page, " Straight", &straight_tune_page);
    add_subpage(&drive_tune_page, " Short", &short_tune_page);
    add_subpage(&drive_tune_page, " Curve", &curve_tune_page);
    add_value_float_format(&drive_tune_page, "ShortTH",
                           &g_mc_short_threshold,
                           0.05f, 1, 2, motion_params_changed);
    add_value_float_format(&drive_tune_page, "CurveTH",
                           &g_mc_curve_threshold,
                           0.05f, 1, 2, motion_params_changed);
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
    add_value_float_format(&data_page, "Slope",
                           &disp_slope, 0.1f, 3, 2, NULL);
    add_text(&data_page, "Road", disp_road);
    add_value(&data_page, "Left Motor", &disp_motor_left, 1, NULL);
    add_value(&data_page, "Right Motor", &disp_motor_right, 1, NULL);

    // ---- test 页：demo 修改后立即保存到 SD 卡 ----
    add_title(&test_page, "test", 4);
    if(demo_sd_ready)
    {
        add_value(&test_page, "demo", &demo, 1, demo_save_to_sd);
    }
    else
    {
        add_title(&test_page, "SD Card FAIL", 12);
    }

    // ---- 初始化菜单引擎 ----
    MenuInit(&main_page);
    my_key_init();
}
