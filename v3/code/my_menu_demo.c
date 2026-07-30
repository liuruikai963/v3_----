/*
 * Author: LiuRuiKai
 * Date: 2026-07-07
 *
 * my_menu_demo.c
 *
 *  菜单页面定义：test 页、Camera 页
 */

#include "my_menu_demo.h"
#include "config.h"
#include "my_sd_card.h"
#include "Motion Control.h"
#include "motor.h"
#include "flash.h"

#include <string.h>
#include <stdio.h>

#define DEMO_SD_MAGIC       0x53444445u
#define MOTOR_TEST_SPEED    1500
#define STRINGIFY_VALUE_(x) #x
#define STRINGIFY_VALUE(x)  STRINGIFY_VALUE_(x)

// ======================== 菜单页面定义 ========================
struct page main_page    = {0};
struct page speed_page   = {0};
struct page drive_tune_page = {0};
struct page straight_tune_page = {0};
struct page curve_tune_page = {0};
struct page data_page    = {0};
struct page test_page    = {0};
struct page auto_run_page = {0};

// ======================== SD 卡保存变量 ========================
int16 demo = 0;
int16 g_auto_run_switch = 0;
uint8 demo_sd_ready = 0;
static uint8 demo_sd_buf[SD_BLOCK_SIZE];

// ======================== 数据页显示变量 ========================
int16 disp_dev  = 0;
float disp_gyro = 0.0f;
float disp_pd_output = 0.0f;
float disp_gyro_output = 0.0f;
float disp_slope = 0.0f;
char disp_road[8] = "STR";
int16 disp_motor_left = 0;
int16 disp_motor_right = 0;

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
    else
        strcpy(disp_road,
               status.road_type == MC_ROAD_CURVE ? "CURVE " : "STR   ");
    // 直接显示控制器最终下发值：正数=正转，负数=反转，0=停止。
    disp_motor_left = status.motor_left;
    disp_motor_right = status.motor_right;
    // 显示控制器实际使用的 Z 轴角速度。
    disp_gyro = status.gyro_z;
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

// ======================== 摄像头显示 ========================

// 显示巡线控制实际使用的“3×3 滤波图 + 大津阈值”结果，按 LEAVE 返回菜单。
// 本页面不重复计算大津法，也不重新初始化摄像头。
void camera_start_display(void)
{
    MotionControlStatus status;
    MotionControl_SetMode(MC_MODE_CAMERA_PREVIEW);
    oled_clear();
    oled_show_string(0, 0, "Waiting camera");

    while(1)
    {
        // 先检查退出键；即使摄像头没有帧，也不会卡在等待循环里。
        if(key_scan() == 6)
        {
            break;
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
    add_func(&main_page,  " Camera",         camera_start_display);
    add_func(&main_page,  " Motor Test",     motor_test_page);
    add_func(&main_page,  " Track Test",     track_test_page);
    add_subpage(&main_page, " Auto Run",     &auto_run_page);

    // ---- 速度与寻线参数页（共6项，不产生滚动） ----
    add_value(&speed_page, "AimRow", &g_mc_aim_row, 1, motion_params_changed);
    add_value(&speed_page, "DeadZone", &g_mc_steer_deadzone, 1, motion_params_changed);
    add_value_uint8(&speed_page, "TrackTH", &g_mc_track_threshold, 1, motion_params_changed);
    add_value(&speed_page, "RunTime", &g_mc_auto_run_timeout, 1, motion_params_changed);
    add_value_float_format(&speed_page, "DevAlpha", &g_mc_dev_lpf_alpha,
                           0.05f, 1, 2, motion_params_changed);
    add_func(&speed_page, " [Save Flash]", mc_param_save_callback);

    // ---- 驱动调参总页（共5项，不产生滚动） ----
    add_subpage(&drive_tune_page, " Straight", &straight_tune_page);
    add_subpage(&drive_tune_page, " Curve", &curve_tune_page);
    add_value_float_format(&drive_tune_page, "CurveTH",
                           &g_mc_curve_threshold,
                           0.05f, 1, 2, motion_params_changed);
    add_value(&drive_tune_page, "GyroKd",
              &g_mc_gyro_kd, 1, motion_params_changed);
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
