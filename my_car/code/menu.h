/*
 * menu.h
 *
 *  Created on: 2021年12月1日
 *      Author: hxy
 */

#ifndef CORE_HDU_LIBRARIES_MENU_H_
#define CORE_HDU_LIBRARIES_MENU_H_

#include "stdint.h"
#include "zf_device_oled.h"
#include "zf_driver_gpio.h"
#include "board_config.h"

//结构体定义
enum item_type                                     //菜单选项类型
{
    subpage = 1,                    //页面跳转 子页面
    value,
    switc,
    func,
    value_float,
    value_int32,
    value_uint8,
    value_text,
    title
};

struct item                                     //菜单选项
{
    uint8 type;                         //类型：item_type 枚举，用 uint8 节省 RAM

    union                               //整数类 item 用 dlt，浮点类 item 用 dlt_float，共用省 RAM
    {
        int32 dlt;                      //每次改动的差值 用于 value
        float  dlt_float;               //浮点步长
    };
    uint8 float_int_digits;             // float显示的整数位数
    uint8 float_frac_digits;            // float显示的小数位数
    void *addr;                         //储存在oled上的值 子页为地址 函数为地址
    void (*chf)(void);                   //函数指针

    const char *name;                   //菜单显示名称指针（原 char name[20]，改为指针省 RAM）
};
struct huan
{
  int16_t  number;
};
struct pd
{
  float p;
  float p_out;
  float d;
  float d_out;
  float cs;
  float cs_out;
  float sd;
};

struct page
{
    uint8 rpos;                          //上一位
    uint8 pos;                           //当前位置
    uint8 count;
    uint8 dymantic_page;                 //动态页

    struct item itemlist[35];
};

//菜单
/********************************************My*****************************************************/

//#define MKEY_1       E1                      // up
//#define MKEY_2       E2                      // down
//#define MKEY_3       E5                      // add
//#define MKEY_4       E4                      // sub
//#define MKEY_5       E6                      // enter
//#define MKEY_6       E3                      // leave


// 按键引脚由 board_config.h 统一管理（两套硬件方案切换）
#define MKEY_1       BOARD_KEY_1                 // K1 up
#define MKEY_2       BOARD_KEY_2                 // down
#define MKEY_3       BOARD_KEY_3                 // add
#define MKEY_4       BOARD_KEY_4                 // sub
#define MKEY_5       BOARD_KEY_5                 // enter
#define MKEY_6       BOARD_KEY_6                 // leave


//#define KEY_8       P33_13                       //other1
//#define KEY_9       P33_12                       //other2
//#define KEY_7       C3                        //喂狗flag
/***************************************************************************************************/

#define KEY_DelayTime   100                     //按键扫描延时时间
extern uint32 cntpage;//页数
extern struct page *navigate[32];//指针

//功能函数声明
//函数声明
void add_subpage(struct page * tg, char * name, struct page * v);
void add_value(struct page * tg, char * name, int16 * v, int16 dt, void (*changedCallBack)());
void add_value_uint8(struct page * tg, char * name, uint8 * v, uint8 dt, void (*changedCallBack)());
void add_value_float(struct page * tg, char * name, float * v, float dt, void (*changedCallBack)());
void add_value_float_format(struct page * tg, char * name, float * v, float dt,
                            uint8 int_digits, uint8 frac_digits,
                            void (*changedCallBack)());
void add_text(struct page * tg, char * name, char * text);
void add_switc(struct page * tg, char * name, int16 * v, void (*operate)());
void add_func(struct page * tg, char * name, void (*v)());
void add_value_int32(struct page * tg, char * name, int32 * v, int32 dt, void (*changedCallBack)());
void MenuRender(char full_update);
void OLED_BeginUpdate(void);
void MenuCmd(char cmd);
void my_key_init(void);//按键初始化
char key_scan(void);
void MenuInit(struct page *mainpage);
void OLED_EndUpdate(void);

#endif /* CORE_HDU_LIBRARIES_MENU_H_ */
