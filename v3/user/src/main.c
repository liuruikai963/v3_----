/*********************************************************************************************************************
* CH32V307VCT6 Opensourec Library 即（CH32V307VCT6 开源库）是一个基于官方 SDK 接口的第三方开源库
* Copyright (c) 2022 SEEKFREE 逐飞科技
*
* 本文件是CH32V307VCT6 开源库的一部分
*
* CH32V307VCT6 开源库 是免费软件
* 您可以根据自由软件基金会发布的 GPL（GNU General Public License，即 GNU通用公共许可证）的条款
* 即 GPL 的第3版（即 GPL3.0）或（您选择的）任何后来的版本，重新发布和/或修改它
*
* 本开源库的发布是希望它能发挥作用，但并未对其作任何的保证
* 甚至没有隐含的适销性或适合特定用途的保证
* 更多细节请参见 GPL
*
* 您应该在收到本开源库的同时收到一份 GPL 的副本
* 如果没有，请参阅<https://www.gnu.org/licenses/>
*
* 额外注明：
* 本开源库使用 GPL3.0 开源许可证协议 以上许可申明为译文版本
* 许可申明英文版在 libraries/doc 文件夹下的 GPL3_permission_statement.txt 文件中
* 许可证副本在 libraries 文件夹下 即该文件夹下的 LICENSE 文件
* 欢迎各位使用并传播本程序 但修改内容时必须保留逐飞科技的版权声明（即本声明）
*
* 文件名称          main
* 公司名称          成都逐飞科技有限公司
* 版本信息          查看 libraries/doc 文件夹内 version 文件 版本说明
* 开发环境          MounRiver Studio V1.8.1
* 适用平台          CH32V307VCT6
* 店铺链接          https://seekfree.taobao.com/
*
* 修改记录
* 日期                                      作者                             备注
* 2022-09-15        大W            first version
********************************************************************************************************************/
#include "zf_common_headfile.h"
#include "my_menu_demo.h"


static uint8 sd_test_buffer[SD_BLOCK_SIZE];

static void sd_boot_test (void)
{
    uint8 result;

    oled_clear();
    oled_show_string(0, 0, "SD init...");

    result = sd_init();
    if(result != 0)
    {
        oled_clear();
        oled_show_string(0, 0, "SD init FAIL");
        oled_show_string(0, 1, "code:");
        oled_show_uint(36, 1, result, 2);
        while(1)
        {
            system_delay_ms(100);
        }
    }

    result = SD_read_sector_data(sd_test_buffer, 0, 1);
    oled_clear();
    if(result == 0)
    {
        oled_show_string(0, 0, "SD test OK");
        oled_show_string(0, 1, "sectors:");
        oled_show_uint(48, 1, sd_get_block_count(), 10);
    }
    else
    {
        oled_show_string(0, 0, "SD read FAIL");
        oled_show_string(0, 1, "code:");
        oled_show_uint(36, 1, result, 2);
        while(1)
        {
            system_delay_ms(100);
        }
    }
    system_delay_ms(2000);
}



// *************************** 特殊硬件接线说明 ***************************
// 使用逐飞科技 WCH-LINK 下载器调试时
//      直接将下载器排线正确插接至核心板的下载调试接口即可
// 总钻风摄像头排线转接板 对应摄像头排线接口 注意方向
//      模块引脚            单片机引脚
//      TXD                 查看 zf_device_mt9v03x.h 中 MT9V03X_COF_UART_TX 宏定义 默认 D2   摄像头的 UART-TX 引脚 需要接单片机 RX 脚
//      RXD                 查看 zf_device_mt9v03x.h 中 MT9V03X_COF_UART_RX 宏定义 默认 C12  摄像头的 UART-RX 引脚 需要接单片机 TX 脚
//      D0                  查看 zf_device_mt9v03x.h 中 MT9V03X_D0_PIN      宏定义 默认 A9
//      D1                  查看 zf_device_mt9v03x.h 中 MT9V03X_D1_PIN      宏定义 默认 A10
//      D2                  查看 zf_device_mt9v03x.h 中 MT9V03X_D2_PIN      宏定义 默认 C8
//      D3                  查看 zf_device_mt9v03x.h 中 MT9V03X_D3_PIN      宏定义 默认 C9
//      D4                  查看 zf_device_mt9v03x.h 中 MT9V03X_D4_PIN      宏定义 默认 C11
//      D5                  查看 zf_device_mt9v03x.h 中 MT9V03X_D5_PIN      宏定义 默认 B6
//      D6                  查看 zf_device_mt9v03x.h 中 MT9V03X_D6_PIN      宏定义 默认 B8
//      D7                  查看 zf_device_mt9v03x.h 中 MT9V03X_D7_PIN      宏定义 默认 B9
//      PCLK                查看 zf_device_mt9v03x.h 中 MT9V03X_PCLK_PIN    宏定义 默认 A6
//      VSYNC               查看 zf_device_mt9v03x.h 中 MT9V03X_VSY_PIN     宏定义 默认 A5
//      HSYNC               查看 zf_device_mt9v03x.h 中 MT9V03X_HERF_PIN    宏定义 默认 A4




int main (void)
{

    clock_init(SYSTEM_CLOCK_144M);                                              // 初始化芯片时钟 工作频率为 144MHz
    debug_init();                                                               // Debug UART3: TX=B10, RX=B11


    // UART4 初始化：电机数据上报到山外上位机 TX=B0 RX=B1
    uart_init(UART_4, 115200, UART4_MAP1_TX_B0, UART4_MAP1_RX_B1);


    //oled初始化
    oled_init();

    // SD 卡开机自检：初始化并只读 0 号扇区，不修改卡内数据
    sd_boot_test();

    // 运动控制模块初始化（内部完成：电机、摄像头、IMU）
    MotionControl_Init();

    // 从 Flash 加载运动控制参数（覆盖默认值）
    mc_param_load_from_flash();
    MotionControl_ApplyParams();

    // 定时器中断：TIM2用于10ms控制任务，TIM3用于100ms串口发送ADC数据
    pit_ms_init(TIM2_PIT,10);
    pit_ms_init(TIM3_PIT,100);

    // 独立看门狗初始化：超时约 4 秒，避免 SD 卡写入时误复位
    IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);    // 允许修改 IWDG 寄存器
    IWDG_SetPrescaler(IWDG_Prescaler_64);            // 预分频 64（计数器时钟 = 40kHz / 64 = 625Hz）
    IWDG_SetReload(499);                              // 计数值 (499+1) / 625 = 0.8s
    IWDG_ReloadCounter();                             // 加载初始值
    IWDG_Enable();                                    // 使能独立看门狗

    // 菜单初始化（OLED 按键菜单）
    menu_demo_init();

    while(1)
    {
        // Heavy vision work stays outside TIM2 interrupt context.
        MotionControl_ProcessFrame();

        // Feed only after safety-critical background work returns.
        IWDG_ReloadCounter();

        // 按键扫描 -> 菜单命令处理
        char key = key_scan();
        if(key) {
            struct page *prev_page = navigate[cntpage];
            MenuCmd(key);
            // 离开 Auto Run 页面时强制停止巡线、关闭开关并清除锁定标志
            if (prev_page == &auto_run_page && navigate[cntpage] != &auto_run_page) {
                MotionControl_ExitAutoRun();
                g_auto_run_switch = 0;
                MotionControl_ClearAutoRunLock();
            }
            // 进入 Data 页面：静默计算电机值但不输出（车不动）
            if (prev_page != &data_page && navigate[cntpage] == &data_page) {
                MotionControl_DisableMotorOutput();
                MotionControl_EnterAutoRun();
            }
            // 离开 Data 页面：恢复，停止巡线计算
            if (prev_page == &data_page && navigate[cntpage] != &data_page) {
                MotionControl_ExitAutoRun();
                MotionControl_EnableMotorOutput();
            }
        }

        // 如果当前在动态页面，无按键时也刷新数据
        if(!key && navigate[cntpage] && navigate[cntpage]->dymantic_page)
        {
            imu_page_update();
            MenuRender(0);
            // Keep processing camera frames while throttling OLED refresh.
            for(uint8 refresh_wait = 0; refresh_wait < 5; refresh_wait++)
            {
                MotionControl_ProcessFrame();
                IWDG_ReloadCounter();
                system_delay_ms(10);
            }
        }



//        //摄像头显示备用例程
//        if(mt9v03x_finish_flag)
//        {
//            oled_displayimage03x((const uint8 *)mt9v03x_image, 64);
//            mt9v03x_finish_flag = 0;
//        }


    }
}
