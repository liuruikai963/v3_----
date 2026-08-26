/*
 * my_buzzer.c
 *
 * 有源蜂鸣器驱动：高电平触发（GPIO 拉高响、拉低停）——已按实际测试确认。
 * 引脚 BOARD_BUZZER_PIN 由 board_config.h 按套别切换。
 *
 * 非阻塞响：buzzer_beep_ms() 记录响的滴答数后立即返回，
 * 由外部每 5ms 调用一次 buzzer_tick() 完成倒计时并自动关闭。
 */

#include "my_buzzer.h"
#include "board_config.h"

// 非阻塞响剩余滴答数（5ms/滴答）；0=未在响
static volatile int16 g_buzzer_on_ticks = 0;

void buzzer_init(void)
{
    /* 输出模式，初始低电平（不响） */
    gpio_init(BOARD_BUZZER_PIN, GPO, GPIO_LOW, GPIO_PIN_CONFIG);
    g_buzzer_on_ticks = 0;
}

void buzzer_on(void)
{
    gpio_set_level(BOARD_BUZZER_PIN, GPIO_HIGH);  // 高电平触发响
}

void buzzer_off(void)
{
    gpio_set_level(BOARD_BUZZER_PIN, GPIO_LOW);   // 低电平停止
}

/* 非阻塞响 ms 毫秒后自动关（5ms 取整，至少响一帧） */
void buzzer_beep_ms(uint16 ms)
{
    g_buzzer_on_ticks = (int16)(ms / 5u);
    if(g_buzzer_on_ticks <= 0)
        g_buzzer_on_ticks = 1;
    buzzer_on();
}

/* 5ms 周期调用：倒计时到 0 自动关闭蜂鸣器 */
void buzzer_tick(void)
{
    if(g_buzzer_on_ticks > 0)
    {
        if(--g_buzzer_on_ticks == 0)
            buzzer_off();
    }
}
