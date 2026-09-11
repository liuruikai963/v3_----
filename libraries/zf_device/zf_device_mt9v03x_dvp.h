/*********************************************************************************************************************
* CH32V307VCT6 开源库 | CH32V307VCT6 底层驱动，基于MounRiver SDK接口实现硬件驱动代码
* Copyright (c) 2022 SEEKFREE 逐飞科技
*
* 本文件为 CH32V307VCT6 MT9V03X 摄像头驱动头文件
*
* CH32V307VCT6 开源库说明
* 本开源工程遵循开源协议 GPL(GNU General Public License)，通用公共许可证
* 使用 GPL 第3版本 GPL3.0，允许使用者自由使用、修改、分发/商用
*
* 开源代码仅供学习交流使用，作者不承担任何使用引发的硬件损坏、事故相关责任；无商业担保
* 详细协议内容查阅 GPL 官方文档
*
* 使用本开源库同时你会获得一份 GPL 协议副本
* 协议官网 <https://www.gnu.org/licenses/>
*
* 重要备注
* 本开源库使用 GPL3.0 开源协议，未经许可禁止闭源二次分发
* 协议文本存放路径 libraries/doc GPL3_permission_statement.txt 文件
* 协议文件存放路径 libraries 根目录 LICENSE 文件
* 在产品中使用、修改代码时，请保留逐飞版权声明，不可删除
*
* 文件名称          zf_device_mt9v03x
* 公司名称          郑州逐飞科技有限公司
* 版本信息          查阅 libraries/doc 目录 version 文件版本说明
* 编译环境          MounRiver Studio V1.8.1
* 硬件平台          CH32V307VCT6
* 技术网店          https://seekfree.taobao.com/
*
* 修改记录
* 日期                     修改人                          备注
* 2021-12-23        W            接收图像完成标志位增加volatile修饰
* 2022-03-26        W            修改部分参数注释说明
* 2022-09-15        W            首个正式版本
********************************************************************************************************************/
/*********************************************************************************************************************
* 硬件接线说明
*                   ------------------------------------
*                   模块引脚            单片机引脚
*                   TXD                 查看 zf_device_mt9v03x.h 内 MT9V03X_COF_UART_TX        配置
*                   RXD                 查看 zf_device_mt9v03x.h 内 MT9V03X_COF_UART_RX        配置
*                   D0                  查看 zf_device_mt9v03x.h 内 MT9V03X_D0_PIN             配置
*                   D1                  查看 zf_device_mt9v03x.h 内 MT9V03X_D1_PIN             配置
*                   D2                  查看 zf_device_mt9v03x.h 内 MT9V03X_D2_PIN             配置
*                   D3                  查看 zf_device_mt9v03x.h 内 MT9V03X_D3_PIN             配置
*                   D4                  查看 zf_device_mt9v03x.h 内 MT9V03X_D4_PIN             配置
*                   D5                  查看 zf_device_mt9v03x.h 内 MT9V03X_D5_PIN             配置
*                   D6                  查看 zf_device_mt9v03x.h 内 MT9V03X_D6_PIN             配置
*                   D7                  查看 zf_device_mt9v03x.h 内 MT9V03X_D7_PIN             配置
*                   PCLK                查看 zf_device_mt9v03x.h 内 MT9V03X_PCLK_PIN           配置
*                   VSYNC               查看 zf_device_mt9v03x.h 内 MT9V03X_VSY_PIN            配置
*                   HSYNC               查看 zf_device_mt9v03x.h 内 MT9V03X_HERF_PIN           配置
*                   ------------------------------------
********************************************************************************************************************/

#ifndef _zf_device_mt9v03x_h_
#define _zf_device_mt9v03x_h_


#include "zf_common_typedef.h"


//--------------------------------------------------------------------------------------------------
// 硬件引脚配置
//--------------------------------------------------------------------------------------------------
#define MT9V03X_COF_UART        (UART_5     )                		// 摄像头配置所使用串口
#define MT9V03X_COF_BAUR        (9600       )                		// 摄像头串口波特率
#define MT9V03X_COF_UART_TX     (UART5_MAP0_RX_D2)           		// 配置串口TX引脚 对应模块RX引脚
#define MT9V03X_COF_UART_RX     (UART5_MAP0_TX_C12)          		// 配置串口RX引脚 对应模块TX引脚

#define MT9V03X_COF_IIC_DELAY   (500)                               // SCCB IIC 时序延时
#define MT9V03X_COF_IIC_SCL     (D2 )                               // SCCB IIC时钟引脚
#define MT9V03X_COF_IIC_SDA     (C12)                               // SCCB IIC数据引脚

#define MT9V03X_D0_PIN      	(A9	)
#define MT9V03X_D1_PIN      	(A10)
#define MT9V03X_D2_PIN      	(C8 )
#define MT9V03X_D3_PIN      	(C9 )
#define MT9V03X_D4_PIN      	(C11)
#define MT9V03X_D5_PIN      	(B6 )
#define MT9V03X_D6_PIN      	(B8 )
#define MT9V03X_D7_PIN      	(B9 )
	
#define MT9V03X_PCLK_PIN    	(A6 )
#define MT9V03X_VSY_PIN     	(A5 )
#define MT9V03X_HERF_PIN    	(A4 )
#define MT9V03X_INIT_TIMEOUT    (200)                          	// 默认摄像头初始化超时时间，单位ms

//--------------------------------------------------------------------------------------------------
// 摄像头默认参数配置，可在此修改摄像头基础参数
//--------------------------------------------------------------------------------------------------
#define MT9V03X_W               (188)                           	// 图像宽度     范围 [1-752]
#define MT9V03X_H               (70)                           	// 图像高度     范围 [1-480]
#define MT9V03X_IMAGE_SIZE      ( MT9V03X_W * MT9V03X_H )           // 图像总像素大小，不能超过65535
#define MT9V03X_COF_BUFFER_SIZE ( 64  )                             // 串口指令缓存大小，建议64

#define MT9V03X_AUTO_EXP_DEF    (0  )                           	// 自动曝光使能     默认关闭自动曝光  范围 [0-63] 0为关闭
																	//                  开启自动曝光后 EXP_TIME参数不再生效，由摄像头自动调节曝光时间
																	//                  一般不建议开启自动曝光，赛道光线变化会造成图像灰度剧烈波动，影响图像识别
#define MT9V03X_EXP_TIME_DEF    (450)                           	// 曝光时间         摄像头未开启自动曝光时生效，此数值为默认曝光参数
#define MT9V03X_FPS_DEF         (75 )                           	// 图像帧率         摄像头未开启自动调节FPS时生效，此数值为默认帧率
#define MT9V03X_LR_OFFSET_DEF   (0  )                           	// 图像水平偏移   正值右移   负值左移  宽度为188 376 752时无法偏移
																	//                  摄像头偏移参数和自动偏移互斥，开启自动偏移后无法手动设置偏移
#define MT9V03X_UD_OFFSET_DEF   (0  )                           	// 图像垂直偏移   正值下移   负值上移  高度为120 240 480时无法偏移
																	//                  摄像头偏移参数和自动偏移互斥，开启自动偏移后无法手动设置偏移
#define MT9V03X_GAIN_DEF        (25 )                           	// 图像模拟增益     范围 [16-64] 配合曝光时间调节画面亮度
#define MT9V03X_PCLK_MODE_DEF   (1  )                           	// 像素时钟模式     范围 [0-1]    默认0，可选参数[0:下降沿输出,1:上升沿输出]
                                                                    //                  CH32V307的DVP接口与STM32的DCMI时序存在差异，必须设置为1
                                                                    //                  该参数仅 MT9V034 V1.5及以上硬件版本支持
																				
// 摄像头指令枚举
typedef enum
{
    MT9V03X_INIT = 0,                              						// 摄像头初始化指令
    MT9V03X_AUTO_EXP,                              						// 自动曝光配置指令
    MT9V03X_EXP_TIME,                              						// 曝光时间配置指令
    MT9V03X_FPS,                                   						// 摄像头帧率配置指令
    MT9V03X_SET_COL,                               						// 图像宽度配置
    MT9V03X_SET_ROW,                               						// 图像高度配置
    MT9V03X_LR_OFFSET,                             						// 图像水平偏移配置指令
    MT9V03X_UD_OFFSET,                             						// 图像垂直偏移配置指令
    MT9V03X_GAIN,                                  						// 图像增益配置指令
    MT9V03X_PCLK_MODE,                             						// 像素时钟模式配置指令(仅支持MT9V034 V1.5及以上硬件版本)
    MT9V03X_CONFIG_FINISH,                         						// 参数配置完成，发送此指令锁定参数
						
    MT9V03X_COLOR_GET_WHO_AM_I = 0xEF,						
    MT9V03X_SET_EXP_TIME = 0XF0,                   						// 直接设置曝光时间指令
    MT9V03X_GET_STATUS,                            						// 获取摄像头状态指令
    MT9V03X_GET_VERSION,                           						// 读取硬件版本指令
						
    MT9V03X_SET_ADDR = 0XFE,                       						// SCCB寄存器地址设置指令
    MT9V03X_SET_DATA                               						// SCCB寄存器数据设置指令
}m9v03x_cmd_enum;


// 摄像头配置接口类型枚举
typedef enum
{
    MT9V03X_UART,	// 使用串口配置摄像头
    MT9V03X_SCCB,	// 使用SCCB(IIC)配置摄像头
}mt9v03x_type_enum;

extern volatile vuint8    mt9v03x_finish_flag;//单帧图像接收完成标志位
extern uint8    mt9v03x_image[MT9V03X_H][MT9V03X_W];

void   mt9v03x_uart_callback      (void);
void   mt9v03x_handler            (void);
uint16 mt9v03x_get_version        (void);
uint8  mt9v03x_set_exposure_time  (uint16 light);
uint8  mt9v03x_set_reg            (uint8 addr, uint16 data);
uint8  mt9v03x_init               (void);

#endif
