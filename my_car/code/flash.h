/*
 * flash.h
 *
 *  Created on: 2026年7月6日
 *      Author: user
 *
 *  Flash 参数存储模块封装
 *  使用逐飞库 zf_driver_flash.h 的 API 实现参数掉电不丢失
 */

#ifndef CODE_FLASH_H_
#define CODE_FLASH_H_

#include "stdint.h"
#include "zf_common_typedef.h"

// Flash 存储状态标志：1 = 已有有效参数，0 = 空白/无效
extern uint8 flash_params_valid;

// 从 Flash 加载运动控制参数（上电时在 MotionControl_Init 之后调用）
void mc_param_load_from_flash(void);

// 保存运动控制参数到 Flash（菜单 [Save Flash] 调用）
void mc_param_save_to_flash(void);

#endif /* CODE_FLASH_H_ */
