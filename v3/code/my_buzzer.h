/*
 * my_buzzer.h
 *
 * 有源蜂鸣器驱动（高电平触发，引脚由 board_config.h 两套板统一管理）
 *
 * 提供：
 *   buzzer_init()      初始化 GPIO（默认不响）
 *   buzzer_on()        响（持续，直到 buzzer_off）
 *   buzzer_off()       停
 *   buzzer_beep_ms()   非阻塞响指定毫秒后自动关（需周期调用 buzzer_tick）
 *   buzzer_tick()      5ms 周期调用，驱动非阻塞响的自动关闭
 */

#ifndef CODE_MY_BUZZER_H_
#define CODE_MY_BUZZER_H_

#include "zf_common_headfile.h"

void buzzer_init(void);
void buzzer_on(void);
void buzzer_off(void);
void buzzer_beep_ms(uint16 ms);
void buzzer_tick(void);

#endif /* CODE_MY_BUZZER_H_ */
