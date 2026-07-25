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
#define MOTOR_TEST_SPEED    10
#define STRINGIFY_VALUE_(x) #x
#define STRINGIFY_VALUE(x)  STRINGIFY_VALUE_(x)

// ======================== 菜单页面定义 ========================
struct page main_page    = {0};
struct page speed_page   = {0};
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
int16 disp_curve = 0;
int16 disp_motor_left = 0;
int16 disp_motor_right = 0;

// 刷新 imu660ra 页面数据（main 循环中调用）
void imu_page_update(void)
{
    disp_dev  = MotionControl_GetDeviation();
    disp_curve = MotionControl_GetCurveDegree();
    // 直接显示控制器最终下发值：正数=正转，负数=反转，0=停止。
    MotionControl_GetMotorOutput(&disp_motor_left, &disp_motor_right);
    // 显示控制器实际使用的 Z 轴角速度，不再显示截断后的近似整数。
    disp_gyro = MotionControl_GetGyroZ();
}

// ======================== 回调函数 ========================

// Speed Tune 参数修改回调：立即同步到 MotionControl 模块内部
static void cruise_changed(void)  { MotionControl_SetCruiseSpeed(g_mc_cruise_speed); }
static void ksteer_changed(void)  { MotionControl_SetKSteer(g_mc_k_steer); }
static void curve_gain_changed(void) { MotionControl_SetCurveGain(g_mc_curve_gain); }
static void out_track_changed(void) { MotionControl_SetOutTrackRows(g_mc_out_track_rows); }
static void track_th_changed(void) { MotionControl_SetTrackThreshold(g_mc_track_threshold); }
static void deadzone_changed(void) { MotionControl_SetSteerDeadZone(g_mc_steer_deadzone); }
static void auto_run_timeout_changed(void) { MotionControl_SetAutoRunTimeout(g_mc_auto_run_timeout); }
static void curve_speed_coef_changed(void) { MotionControl_SetCurveSpeedCoef(g_mc_curve_speed_coef); }

// Auto Run 开关回调：ON 使能巡线，OFF 停止电机
// 超时或出线后必须退出重进才能重新开启
static void auto_run_operate(void) {
    if (g_auto_run_switch) {
        if (MotionControl_IsAutoRunLocked()) {
            g_auto_run_switch = 0;  // 已锁，拒绝开启
            return;
        }
        MotionControl_EnterAutoRun();
    } else {
        MotionControl_ExitAutoRun();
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
    MotionControl_EnterCameraPreview();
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
            oled_show_gray_image_flip(
                0, 0,
                MotionControl_GetProcessedImage(),
                MC_IMAGE_W, MC_IMAGE_H,
                128, 64,
                MotionControl_GetOtsuThreshold());
        }

        IWDG_ReloadCounter();
    }

    MotionControl_ExitCameraPreview();
    MenuRender(1);
}

void motor_test_page(void)
{
    // 进入后暂停巡线和转向环；每次只测一个电机，方向与接线更容易确认。
    MotionControl_EnterMotorTest();
    oled_clear();
    oled_show_string(0, 0, "Motor Test " STRINGIFY_VALUE(MOTOR_TEST_SPEED) "%");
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
    MotionControl_ExitMotorTest();
    MenuRender(1);
}

void steer_test_page(void)
{
    int16 motor_l, motor_r;
    int16 dev;
    char buf[17];

    MotionControl_EnterSteerTest();
    oled_clear();
    oled_show_string(0, 0, "Dev:+00 Exp:R");

    while(1)
    {
        char key = key_scan();
        if(key == 1) {
            MotionControl_SetSteerTestDev(20);
        } else if(key == 2) {
            MotionControl_SetSteerTestDev(-20);
        } else if(key == 5) {
            MotionControl_SetSteerTestDev(0);
        } else if(key == 6)
        {
            break;
        }

        MotionControl_GetMotorOutput(&motor_l, &motor_r);
        dev = MotionControl_GetTestDeviation();

        oled_show_string(0, 0, "                ");
        oled_show_string(0, 1, "                ");
        oled_show_string(0, 3, "                ");

        snprintf(buf, sizeof(buf), "Dev:%+3d", dev);
        oled_show_string(0, 0, buf);
        if (dev > 0) {
            oled_show_string(56, 0, "Exp:R");
        } else if (dev < 0) {
            oled_show_string(56, 0, "Exp:L");
        } else {
            oled_show_string(56, 0, "Exp:S");
        }

        snprintf(buf, sizeof(buf), "L:%+3d R:%+3d", motor_l, motor_r);
        oled_show_string(0, 1, buf);

        if (motor_l < motor_r) {
            oled_show_string(0, 3, "Act:L");
        } else if (motor_l > motor_r) {
            oled_show_string(0, 3, "Act:R");
        } else {
            oled_show_string(0, 3, "Act:S");
        }

        system_delay_ms(50);
        IWDG_ReloadCounter();
    }

    MotionControl_ExitSteerTest();
    MenuRender(1);
}

// ======================== 出线测试页面 ========================

void track_test_page(void)
{
    char buf[17];
    uint8 valid;
    uint8 avg;

    MotionControl_EnterCameraPreview();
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
            valid = MotionControl_GetLineValid();
            avg   = MotionControl_GetNearAvg();

            snprintf(buf, sizeof(buf), "OutTrack: %s", valid ? " NO" : "YES");
            oled_show_string(0, 2, buf);

            snprintf(buf, sizeof(buf), "Avg: %3u", avg);
            oled_show_string(0, 4, buf);
        }

        system_delay_ms(20);
        IWDG_ReloadCounter();
    }

    MotionControl_ExitCameraPreview();
    MenuRender(1);
}

// ======================== 菜单初始化 ========================

void menu_demo_init(void)
{
    // ---- 首页 ----
    add_subpage(&main_page, " Speed Tune",    &speed_page);
    add_subpage(&main_page, " Data",         &data_page);
    //add_subpage(&main_page, " test",         &test_page);   // 暂不使用
    add_func(&main_page,  " Camera",         camera_start_display);
    add_func(&main_page,  " Motor Test",     motor_test_page);
    add_func(&main_page,  " Steer Test",     steer_test_page);
    add_func(&main_page,  " Track Test",     track_test_page);
    add_subpage(&main_page, " Auto Run",     &auto_run_page);

    // ---- 速度调参页（实时修改，按 ENTER 保存到 Flash） ----
    add_value(&speed_page, "Cruise",   &g_mc_cruise_speed, 1,     cruise_changed);
    add_value_float(&speed_page, "KSteer", &g_mc_k_steer,   0.1f, ksteer_changed);
    add_value_float(&speed_page, "CurveGain", &g_mc_curve_gain, 0.1f, curve_gain_changed);
    add_value_float(&speed_page, "CurveDcl", &g_mc_curve_speed_coef, 0.1f, curve_speed_coef_changed);
    add_value(&speed_page, "TrackTH", &g_mc_track_threshold, 1, track_th_changed);
    add_value(&speed_page, "DeadZone", &g_mc_steer_deadzone, 1, deadzone_changed);
    add_value(&speed_page, "RunTime", &g_mc_auto_run_timeout, 1, auto_run_timeout_changed);
    add_func(&speed_page, " [Save Flash]", mc_param_save_callback);

    // ---- 自动巡线页 ----
    add_switc(&auto_run_page, "Run",  &g_auto_run_switch, auto_run_operate);

    // ---- 数据页（动态刷新，显示控制状态） ----
    data_page.dymantic_page = 1;
    add_value(&data_page, "deviation",  &disp_dev,  1, NULL);
    add_value(&data_page, "curveDeg", &disp_curve, 1, NULL);
    add_value_float(&data_page, "gyroZ ctrl", &disp_gyro, 0.1f, NULL);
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
