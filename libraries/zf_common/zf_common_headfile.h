/*********************************************************************************************************************
* CH32V307VCT6 开源库 | CH32V307VCT6 开源底层统一SDK总头文件
* Copyright (c) 2022 SEEKFREE 思飞智能
*
* 本文件为CH32V307VCT6项目通用总头文件
*
* CH32V307VCT6 开源底层说明
* 整套开源工程遵循开源协议 GPL（GNU General Public License）GNU通用公共许可证
* 采用 GPL 第3版本协议 GPL3.0，允许商用、二次分发、修改源码
*
* 开源使用约束说明：
* 开源代码可商用、可二次修改、可分发，无商用版权费用；
* 修改、分发后的工程同样必须遵循完整 GPL 开源协议；
* 完整协议内容参考 GPL 官方网站
* 官方协议地址：<https://www.gnu.org/licenses/>
*
* 开源协议补充说明
* 本开源工程使用 GPL3.0 开源协议，源码永久开源不闭源
* 协议完整文本存放于 libraries/doc 文件夹下 GPL3_permission_statement.txt 文件
* 根目录 libraries 文件夹内 LICENSE 文件存放完整协议文本
* 商用产品使用、修改本开源代码时，不可抹去思飞智能原始版权声明
*
* 文件名          zf_common_headfile
* 厂商            杭州思飞智能科技有限公司
* 版本信息        查看 libraries/doc 内 version 文件版本说明
* 开发环境        MounRiver Studio V1.8.1
* 硬件平台        CH32V307VCT6
* 官方店铺        https://seekfree.taobao.com/
*
* 修改记录
* 日期              作者        备注
* 2022-09-15        小W         第一版发布
********************************************************************************************************************/

#ifndef __HEADFILE_H
#define __HEADFILE_H

#include "stdio.h"
#include "stdint.h"
#include "string.h"

//=================================================== 芯片原厂SDK底层头文件 ===================================================
#include "ch32v30x_adc.h"
#include "ch32v30x_bkp.h"
#include "ch32v30x_can.h"
#include "ch32v30x_crc.h"
#include "ch32v30x_dac.h"
#include "ch32v30x_dbgmcu.h"
#include "ch32v30x_dma.h"
#include "ch32v30x_exti.h"
#include "ch32v30x_flash.h"
#include "ch32v30x_fsmc.h"
#include "ch32v30x_gpio.h"
#include "ch32v30x_i2c.h"
#include "ch32v30x_iwdg.h"
#include "ch32v30x_pwr.h"
#include "ch32v30x_rcc.h"
#include "ch32v30x_rtc.h"
#include "ch32v30x_sdio.h"
#include "ch32v30x_spi.h"
#include "ch32v30x_tim.h"
#include "ch32v30x_usart.h"
#include "ch32v30x_wwdg.h"

//=================================================== 芯片原厂SDK底层头文件 ===================================================

//==================================================== 思飞通用底层基础库 ====================================================
#include "zf_common_clock.h"
#include "zf_common_debug.h"
#include "zf_common_font.h"
#include "zf_common_function.h"
#include "zf_common_interrupt.h"
#include "zf_common_fifo.h"
#include "zf_common_typedef.h"
//==================================================== 思飞通用底层基础库 ====================================================

//=================================================== 外设驱动底层库 ===================================================
#include "zf_driver_adc.h"
#include "zf_driver_delay.h"
#include "zf_driver_dvp.h"
#include "zf_driver_encoder.h"
#include "zf_driver_exti.h"
#include "zf_driver_flash.h"
#include "zf_driver_gpio.h"
//#include "zf_driver_iic.h"
#include "zf_driver_pit.h"
#include "zf_driver_pwm.h"
//#include "zf_driver_soft_iic.h"
//#include "zf_driver_soft_spi.h"
#include "zf_driver_spi.h"
#include "zf_driver_timer.h"
#include "zf_driver_uart.h"
#include "zf_driver_usb_cdc.h"
#include "zf_driver_usb_cdc.h"

//=================================================== 外设驱动底层库 ===================================================

//=================================================== 外部设备器件驱动 ===================================================
#include "zf_device_camera.h"
#include "zf_device_icm20602.h"
#include "zf_device_ips114.h"
#include "zf_device_tft180.h"
#include "zf_device_ips200.h"
#include "zf_device_mt9v03x_dvp.h"
#include "zf_device_mpu6050.h"
#include "zf_device_type.h"
#include "zf_device_wireless_uart.h"
#include "zf_device_oled.h"
#include "zf_device_scc8660_dvp.h"
#include "zf_device_bluetooth_ch9141.h"
#include "zf_device_wireless_ch573.h"
#include "zf_device_wireless_uart.h"
#include "zf_device_virtual_oscilloscope.h"
#include "zf_device_w25q32.h"
#include "zf_device_k24c02.h"
#include "zf_device_aht20.h"
#include "zf_device_wifi_uart.h"
#include "zf_device_imu660ra.h"
#include "zf_device_imu963ra.h"
#include "zf_device_key.h"
#include "zf_device_gnss.h"
#include "zf_device_dl1a.h"
#include "zf_device_dm1xa.h"
#include "zf_device_wifi_spi.h"
#include "zf_device_dl1b.h"

//=================================================== 外部设备器件驱动 ===================================================

//=================================================== 上位机配套工具接口 ===================================================
#include "seekfree_assistant.h"
#include "seekfree_assistant_interface.h"
//=================================================== 上位机配套工具接口 ===================================================

//=================================================== 用户工程自定义业务文件 ===================================================
#include  "motor.h"
#include "pid.h"
#include "config.h"
#include "imu_calculate.h"
#include "menu.h"
#include "my_sd_card.h"
#include "flash.h"
#include "my_menu_demo.h"
#include "Motion Control.h"
#include "Scene_optimization_algorithm.h"
#include "board_config.h"
//=================================================== 用户工程自定义业务文件 ===================================================

#endif
