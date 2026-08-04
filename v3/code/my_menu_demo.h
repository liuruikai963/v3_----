/*
 * Author: LiuRuiKai
 * Date: 2026-07-07
 *
 * my_menu_demo.h
 *
 *  Created on: 2026年7月6日
 */

#ifndef CODE_MY_MENU_DEMO_H_
#define CODE_MY_MENU_DEMO_H_

#include "menu.h"

extern struct page main_page;
extern struct page speed_page;
extern struct page drive_tune_page;
extern struct page straight_tune_page;
extern struct page curve_tune_page;
extern struct page data_page;
extern struct page test_page;
extern struct page auto_run_page;
extern struct page sd_card_page;
extern struct page sd_stable_page;
extern struct page sd_fast_page;
extern struct page sd_other_page;
extern struct page sd_max_page;
extern struct page record_run_page;
extern int16 g_auto_run_switch;
extern int16 g_record_run_switch;

extern int16 demo;

void menu_demo_init(void);
void data_page_update(void);     // 刷新 Data 页的显示变量，main 循环中调用
void menu_dynamic_page_update(void);
void record_run_leave(void);
void demo_load_from_sd(void);
void demo_save_to_sd(void);
void camera_start_display(void);


#endif /* CODE_MY_MENU_DEMO_H_ */
