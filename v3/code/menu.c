/*
 * menu.c
 *
 *  Created on: 2021年12月1日
 *      Author: hxy
 */

#include "menu.h"

#include "zf_common_headfile.h"
//#include "cbt_headfile.h"
uint32 cntpage;//当前菜单层级页数
struct page *navigate[32];//菜单页面栈，最多32级子菜单

enum
{
    KEY_UP = 1,
    KEY_DOWN,
    KEY_ADD,
    KEY_SUB,
    KEY_ENTER,
    KEY_LEAVE,
    KEY_START
}KEY_TYPE;

//-------------------------------------------------------------------------------------------------------------------
//  @brief      向指定页面添加子菜单入口项
//  @param      tg              待添加条目的目标页面结构体指针
//  @param      name            菜单显示名称，最大13个字符
//  @param      v               子页面结构体指针，ENTER键跳转至此页面
//  @return     void
//  @since      v1.0
//  Sample usage:
//-------------------------------------------------------------------------------------------------------------------
void add_subpage(struct page * tg, char * name, struct page * v)
{
    struct item it;
    uint8 i;

    it.type = subpage;
    for(i=0;i<13 && name[i];i++)
        it.name[i] = name[i];
    it.name[i] = 0;
    it.chf = 0;
    it.addr = v;
    tg->itemlist[(int)tg->count++] = it;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief      向页面添加int16整数可调参数项
//  @param      tg                  目标页面指针
//  @param      name                参数显示名称
//  @param      v                   绑定变量的地址
//  @param      dt                  每次加减的步长
//  @param      changedCallBack     参数修改完成后自动执行的回调函数
//  @return     void
//  @since      v1.0
//  Sample usage:
//-------------------------------------------------------------------------------------------------------------------
void add_value(struct page * tg, char * name, int16 * v, int16 dt, void (*changedCallBack)())
{
    struct item it;
    uint8 i;

    it.type = value;
    for(i=0;i<13 && name[i];i++)
            it.name[i] = name[i];
    it.name[i] = 0;
    it.dlt = dt;
    it.chf = changedCallBack;
    it.addr = v;
    tg->itemlist[(int)tg->count++] = it;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief      向页面添加uint8无符号字符型参数项
//  @param      tg                  目标页面指针
//  @param      name                参数显示名称
//  @param      v                   绑定uint8变量地址
//  @param      dt                  调节步长
//  @param      changedCallBack     修改后回调函数
//  @return     void
//  @since      v1.0
//  Sample usage:
//-------------------------------------------------------------------------------------------------------------------
void add_value_uint8(struct page * tg, char * name, unsigned char* v, uint8_t dt, void (*changedCallBack)())
{
    struct item it;
    uint8 i;

    it.type = value_uint8;
    for(i=0;i<10 && name[i];i++)
            it.name[i] = name[i];
    it.name[i] = 0;
    it.dlt = dt;
    it.chf = changedCallBack;
    it.addr = v;
    tg->itemlist[(int)tg->count++] = it;
}


//-------------------------------------------------------------------------------------------------------------------
//  @brief      向页面添加分割标题行（横线装饰）
//  @param      tg                  目标页面指针
//  @param      name                标题文字
//  @param      length              标题文字有效长度
//  @return     void
//  @since      v1.0
//  Sample usage:
//-------------------------------------------------------------------------------------------------------------------
void add_title(struct page * tg, char * name, char length)
{
    struct item it;
    uint8 i;

    it.type = title;
    it.name[0] = ' ';
    for(i=1;i<6;i++)
            it.name[i] = '-';
    for(;i<6+length;i++)
            it.name[i] = name[i - 6];
    for(;i<19;i++)
            it.name[i] = '-';
    it.name[i] = 0;
    tg->itemlist[(int)tg->count++] = it;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief      向页面添加float浮点可调参数项
//  @param      tg                  目标页面指针
//  @param      name                参数名称
//  @param      v                   绑定float变量地址
//  @param      dt                  浮点调节步长
//  @param      changedCallBack     参数修改后执行回调
//  @return     void
//  @since      v1.0
//  Sample usage:
//-------------------------------------------------------------------------------------------------------------------
void add_value_float(struct page * tg, char * name, float * v, float dt, void (*changedCallBack)())
{
    add_value_float_format(tg, name, v, dt, 3, 3, changedCallBack);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief      添加可指定整数/小数显示位数的float参数项
//-------------------------------------------------------------------------------------------------------------------
void add_value_float_format(struct page * tg, char * name, float * v, float dt,
                            uint8 int_digits, uint8 frac_digits,
                            void (*changedCallBack)())
{
    struct item it;
    uint8 i;

    /*
     * 菜单浮点数从 x=78 开始显示，128列屏幕最多剩50像素，
     * 即最多容纳8个6像素字符（符号、整数、小数点和小数）。
     * 同时逐飞 oled_show_float() 不接受0位小数，因此在菜单层统一保护。
     */
    if(int_digits < 1) int_digits = 1;
    if(int_digits > 5) int_digits = 5;
    if(frac_digits < 1) frac_digits = 1;
    if(frac_digits > 6) frac_digits = 6;
    if((uint8)(int_digits + frac_digits) > 6)
        frac_digits = (uint8)(6 - int_digits);

    it.type = value_float;
    for(i=0;i<13 && name[i];i++)
            it.name[i] = name[i];
    it.name[i] = 0;
    it.dlt_float = dt;
    it.float_int_digits = int_digits;
    it.float_frac_digits = frac_digits;
    it.chf = changedCallBack;
    it.addr = v;
    tg->itemlist[(int)tg->count++] = it;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief      添加只读文字项，主要供动态Data页面显示STR/CURVE等状态
//-------------------------------------------------------------------------------------------------------------------
void add_text(struct page * tg, char * name, char * text)
{
    struct item it;
    uint8 i;

    it.type = value_text;
    for(i=0;i<13 && name[i];i++)
        it.name[i] = name[i];
    it.name[i] = 0;
    it.chf = 0;
    it.addr = text;
    tg->itemlist[(int)tg->count++] = it;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief      向页面添加int32长整数可调参数项
//  @param      tg                  目标页面指针
//  @param      name                参数名称
//  @param      v                   绑定int32变量地址
//  @param      dt                  整数调节步长
//  @param      changedCallBack     修改后回调函数
//  @return     void
//  @since      v1.0
//  Sample usage:
//-------------------------------------------------------------------------------------------------------------------
void add_value_int32(struct page * tg, char * name, int32 * v, int32 dt, void (*changedCallBack)())
{
    struct item it;
    uint8 i;

    it.type = value_int32;
    for(i=0;i<13 && name[i];i++)
            it.name[i] = name[i];
    it.name[i] = 0;
    it.dlt = dt;
    it.chf = changedCallBack;
    it.addr = v;
    tg->itemlist[(int)tg->count++] = it;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief      向页面添加开关选项（On/Off切换）
//  @param      tg                  目标页面指针
//  @param      name                开关名称
//  @param      v                   绑定状态变量地址，1=On，0=Off
//  @param      operate             切换状态后执行的回调函数
//  @return     void
//  @since      v1.0
//  Sample usage:
//-------------------------------------------------------------------------------------------------------------------
void add_switc(struct page * tg, char * name, int16 * v, void (*operate)())
{
    struct item it;
    uint8 i;

    it.type = switc;

    for(i=0;i<18 && name[i];i++)
        it.name[i] = name[i];
    it.name[i] = 0;
    it.dlt = 0;
    it.chf = operate;
    it.addr = v;
    tg->itemlist[(int)tg->count++] = it;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief      向页面添加功能按钮，按下ENTER直接执行绑定函数
//  @param      tg                  目标页面指针
//  @param      name                功能按钮显示名称
//  @param      v                   待执行函数指针
//  @return     void
//  @since      v1.0
//  Sample usage:
//-------------------------------------------------------------------------------------------------------------------
void add_func(struct page * tg, char * name, void (*v)())
{
    struct item it;
    uint8 i;

    it.type = func;
    for(i=0;i<20 && name[i];i++)
        it.name[i] = name[i];
    it.name[i] = 0;
    it.chf = 0;
    it.addr = v;
    tg->itemlist[(int)tg->count++] = it;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief      全屏刷新菜单前置操作：清屏并绘制光标
//  @return     void
//  @since      v1.0
//  Sample usage:
//-------------------------------------------------------------------------------------------------------------------
void OLED_BeginUpdate(void)
{
    oled_clear();
    oled_show_string(0,navigate[cntpage]->pos - navigate[cntpage]->rpos, "-");
}

void OLED_EndUpdate(void)
{

}


//-------------------------------------------------------------------------------------------------------------------
//  @brief      菜单渲染刷新函数
//  @param      full_update     1=全屏完整刷新；0=局部仅刷新数值，减少闪烁
//  @return     void
//  @since      v1.0
//  Sample usage:
//-------------------------------------------------------------------------------------------------------------------
void MenuRender(char full_update)
{
    if(full_update)
    {
        OLED_BeginUpdate();

        int tmp = 0;
        for(int i = navigate[cntpage]->rpos; i < navigate[cntpage]->rpos + 8 && i < navigate[cntpage]->count; i++)
        {

            oled_show_string(6,i - navigate[cntpage]->rpos,navigate[cntpage]->itemlist[i].name);

            switch(navigate[cntpage]->itemlist[i].type)
            {
                case title:
                    break;
                case subpage:
                    break;
                case switc:
                    tmp = *((int16*)navigate[cntpage]->itemlist[i].addr);
                    if(tmp)
                        oled_show_string(18*6,i - navigate[cntpage]->rpos,"On");
                    else
                        oled_show_string(18*6,i - navigate[cntpage]->rpos,"Off");
                    break;
                case func:
                    break;
                case value:
                {
                    if(!navigate[cntpage]->dymantic_page)
                    {
                        tmp = *((int16*)navigate[cntpage]->itemlist[i].addr);
                        oled_show_int((uint8)14*6,(uint8)(i - navigate[cntpage]->rpos),( int16) tmp,6);
                    }
                    break;
                }
                case value_uint8:
                {
                    if(!navigate[cntpage]->dymantic_page)
                    {
                        tmp = *((uint8*)navigate[cntpage]->itemlist[i].addr);
                        oled_show_int((uint8)14*6,(uint8)(i - navigate[cntpage]->rpos),(int16)tmp,6);
                    }
                    break;
                }
                case value_float:
                {
                    if(!navigate[cntpage]->dymantic_page)
                    {
                        float temp_float = (*((float*)navigate[cntpage]->itemlist[i].addr));
                        // 逐飞 oled_show_float 要求小数位至少为1；从第78列开始，
                        // 可完整容纳“-10000.0”这类8字符数值而不越过128列屏幕。
                        oled_show_float(13*6,i - navigate[cntpage]->rpos,temp_float,
                            navigate[cntpage]->itemlist[i].float_int_digits,
                            navigate[cntpage]->itemlist[i].float_frac_digits);
                    }
                    break;
                }
                case value_text:
                {
                    oled_show_string(14*6, i - navigate[cntpage]->rpos,
                                     (char *)navigate[cntpage]->itemlist[i].addr);
                    break;
                }
                default: break;
            }
        }

        if(!navigate[cntpage]->dymantic_page) oled_show_string(0,navigate[cntpage]->pos - navigate[cntpage]->rpos,"-");

        OLED_EndUpdate();
    }
    else
    {
        if(navigate[cntpage]->dymantic_page)//动态页面仅刷新数值，不绘制光标、不重绘文字
        {
            for(int i = navigate[cntpage]->rpos; i < navigate[cntpage]->rpos + 8 && i < navigate[cntpage]->count; i++)
            {
                switch(navigate[cntpage]->itemlist[i].type)
                {
                    case value:
                    {
                        int16 tmpv = *((int16*)navigate[cntpage]->itemlist[i].addr);
                        oled_show_int(15*6,i - navigate[cntpage]->rpos,tmpv,6);
                        break;
                    }
                    case value_uint8:
                    {
                        uint8 tmpv = *((uint8*)navigate[cntpage]->itemlist[i].addr);
                        oled_show_int(15*6,i - navigate[cntpage]->rpos,(int16)tmpv,6);
                        break;
                    }
                    case value_int32:
                    {
                        int32 tmpv = *((int32*)navigate[cntpage]->itemlist[i].addr);
                        oled_show_int(15*3,i - navigate[cntpage]->rpos,tmpv, 6);
                        break;
                    }
                    case value_float:
                    {
                        float tmpv = *((float*)navigate[cntpage]->itemlist[i].addr);
                        oled_show_float(13*6,i - navigate[cntpage]->rpos,tmpv,
                            navigate[cntpage]->itemlist[i].float_int_digits,
                            navigate[cntpage]->itemlist[i].float_frac_digits);
                        break;
                    }
                    case value_text:
                    {
                        oled_show_string(14*6, i - navigate[cntpage]->rpos,
                                         (char *)navigate[cntpage]->itemlist[i].addr);
                        break;
                    }
                    default: break;
                }
            }
        }
    }
}

void MenuInit(struct page *mainpage)
{
    navigate[0] = mainpage;

    MenuRender(1);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief      菜单按键逻辑处理核心函数
//  @param      cmd             按键指令编号，0代表无按键
//  @return     void
//  @since      v1.0
//  Sample usage:
//-------------------------------------------------------------------------------------------------------------------

void MenuCmd(char cmd)
{

    if(cmd)
    {
        switch(cmd)
        {
            case KEY_UP:
            {
                if(navigate[cntpage]->dymantic_page)
                {
                    if(navigate[cntpage]->rpos > 0) navigate[cntpage]->rpos--;
                }
                else
                {
                    if(navigate[cntpage]->pos > 0)
                    {
                        navigate[cntpage]->pos--;
                        if(navigate[cntpage]->rpos > navigate[cntpage]->pos) navigate[cntpage]->rpos--;
                    }
                    else
                    {
                        navigate[cntpage]->pos = navigate[cntpage]->count - 1;
                        if(navigate[cntpage]->count > 8) navigate[cntpage]->rpos = navigate[cntpage]->count - 8;
                    }
                }

                break;
            }
            case KEY_DOWN:
            {
                    if(navigate[cntpage]->dymantic_page)
                    {
                        if(navigate[cntpage]->rpos + 8 < navigate[cntpage]->count) navigate[cntpage]->rpos++;
                    }
                    else
                    {
                        if(navigate[cntpage]->pos < navigate[cntpage]->count - 1)
                        {
                            navigate[cntpage]->pos++;
                            if(navigate[cntpage]->rpos < navigate[cntpage]->pos - 7) navigate[cntpage]->rpos++;
                        }
                        else
                        {
                            navigate[cntpage]->pos = 0;
                            navigate[cntpage]->rpos = 0;
                        }
                    }

                    break;
            }
            case KEY_ADD:
            {
                    if(navigate[cntpage]->dymantic_page) return;

                    if(navigate[cntpage]->itemlist[navigate[cntpage]->pos].type == value)
                    {
                        *((int16*)navigate[cntpage]->itemlist[navigate[cntpage]->pos].addr) += navigate[cntpage]->itemlist[navigate[cntpage]->pos].dlt;

                        void (*func)() = navigate[cntpage]->itemlist[navigate[cntpage]->pos].chf;
                        if(func) func();
                    }
                    if(navigate[cntpage]->itemlist[navigate[cntpage]->pos].type == value_uint8)
                    {
                        uint8 *value_addr = (uint8*)navigate[cntpage]->itemlist[navigate[cntpage]->pos].addr;
                        uint32 next_value = (uint32)(*value_addr)
                                          + (uint32)navigate[cntpage]->itemlist[navigate[cntpage]->pos].dlt;
                        *value_addr = (next_value > 255U) ? 255U : (uint8)next_value;

                        void (*func)() = navigate[cntpage]->itemlist[navigate[cntpage]->pos].chf;
                        if(func) func();
                    }
                    if(navigate[cntpage]->itemlist[navigate[cntpage]->pos].type == value_int32)
                    {
                        *((int32*)navigate[cntpage]->itemlist[navigate[cntpage]->pos].addr) += navigate[cntpage]->itemlist[navigate[cntpage]->pos].dlt;

                        void (*func)() = navigate[cntpage]->itemlist[navigate[cntpage]->pos].chf;
                        if(func) func();
                    }
                    if(navigate[cntpage]->itemlist[navigate[cntpage]->pos].type == value_float)
                    {
                        *((float*)navigate[cntpage]->itemlist[navigate[cntpage]->pos].addr) += navigate[cntpage]->itemlist[navigate[cntpage]->pos].dlt_float;

                        void (*func)() = navigate[cntpage]->itemlist[navigate[cntpage]->pos].chf;
                        if(func) func();
                    }
                    break;
            }
            case KEY_SUB:
            {
                    if(navigate[cntpage]->dymantic_page) return;

                    if(navigate[cntpage]->itemlist[navigate[cntpage]->pos].type == value)
                    {
                        *((int16*)navigate[cntpage]->itemlist[navigate[cntpage]->pos].addr) -= navigate[cntpage]->itemlist[navigate[cntpage]->pos].dlt;

                        void (*func)() = navigate[cntpage]->itemlist[navigate[cntpage]->pos].chf;
                        if(func) func();
                    }
                    if(navigate[cntpage]->itemlist[navigate[cntpage]->pos].type == value_uint8)
                    {
                        uint8 *value_addr = (uint8*)navigate[cntpage]->itemlist[navigate[cntpage]->pos].addr;
                        uint32 delta = (uint32)navigate[cntpage]->itemlist[navigate[cntpage]->pos].dlt;
                        *value_addr = ((uint32)(*value_addr) < delta)
                                    ? 0U : (uint8)((uint32)(*value_addr) - delta);

                        void (*func)() = navigate[cntpage]->itemlist[navigate[cntpage]->pos].chf;
                        if(func) func();
                    }
                    if(navigate[cntpage]->itemlist[navigate[cntpage]->pos].type == value_int32)
                    {
                        *((int32*)navigate[cntpage]->itemlist[navigate[cntpage]->pos].addr) -= navigate[cntpage]->itemlist[navigate[cntpage]->pos].dlt;

                        void (*func)() = navigate[cntpage]->itemlist[navigate[cntpage]->pos].chf;
                        if(func) func();
                    }
                    if(navigate[cntpage]->itemlist[navigate[cntpage]->pos].type == value_float)
                    {
                        *((float*)navigate[cntpage]->itemlist[navigate[cntpage]->pos].addr) -= navigate[cntpage]->itemlist[navigate[cntpage]->pos].dlt_float;

                        void (*func)() = navigate[cntpage]->itemlist[navigate[cntpage]->pos].chf;
                        if(func) func();
                    }
                    break;
            }
            case KEY_ENTER:
            {
                    if(navigate[cntpage]->itemlist[navigate[cntpage]->pos].type == subpage)
                    {
                        if(cntpage < 32)
                        {
                                navigate[cntpage + 1] = navigate[cntpage]->itemlist[navigate[cntpage]->pos].addr;
                                cntpage++;
                        }
                    }
                    else if(navigate[cntpage]->itemlist[navigate[cntpage]->pos].type == func)
                    {
                        void (*func)() = navigate[cntpage]->itemlist[navigate[cntpage]->pos].addr;
                        if(func) func();
                        MenuRender(0);
                        return;
                    }
                    else if(navigate[cntpage]->itemlist[navigate[cntpage]->pos].type == switc)
                    {
                        int16 * value = (int16*)navigate[cntpage]->itemlist[navigate[cntpage]->pos].addr;
                        void (*func)() = navigate[cntpage]->itemlist[navigate[cntpage]->pos].chf;
                        if(value)
                        {
                                if(*value) *value = 0;
                                else *value = 1;
                        }
                        if(func) func();
                    }
                break;
            }
            case KEY_LEAVE:
            {
                if(cntpage != 0)
                {
                        cntpage--;
                }
                break;
            }
            case KEY_START:
            {
//                for(uint8 k = 0;k<50;k++)
//                {
//                    int i = -1;
//                    uint8_t start_buf_M[BUFSIZ]={0};
//                    start_buf_M[++i] ='s';
////                    start_buf_M[++i] =dir_forkroad + '0';
////                    start_buf_M[++i] =dir_ku + '0';
////                    start_buf_M[++i] ='\0';
//                    wireless_ch573_send_buff((uint8 *)start_buf_M, 1);
////                    wireless_ch573_send_uint8('s');
////                    wireless_ch573_send_uint8(dir_forkroad);
////                    wireless_ch573_send_uint8(dir_ku);
////                    wireless_ch573_send_uint8('e');
//                }

                break;
            }
            default: break;
        }
        MenuRender(1);
    }
    else MenuRender(0);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief      独立按键扫描函数，带100ms软件消抖
//  @param      void
//  @return     按键编号，无按键返回0
//  @since      v1.0
//  Sample usage:
//-------------------------------------------------------------------------------------------------------------------
char key_scan (void)
{
    if (gpio_get_level(MKEY_1) == 0)
    {
        system_delay_ms(100);
        if ((gpio_get_level(MKEY_1) == 0))
        {
            return 1;
        }
    }

    if (gpio_get_level(MKEY_2) == 0)
    {
        system_delay_ms(100);
        if ((gpio_get_level(MKEY_2) == 0))
        {
            return 2;
        }
    }

    if (gpio_get_level(MKEY_3) == 0)
    {
        system_delay_ms(100);
        if ((gpio_get_level(MKEY_3) == 0))
        {
            return 3;
        }
    }

    if (gpio_get_level(MKEY_4) == 0)
    {
        system_delay_ms(100);
        if ((gpio_get_level(MKEY_4) == 0))
        {
            return 4;
        }
    }

    if (gpio_get_level(MKEY_5) == 0)
    {
        system_delay_ms(100);
        if ((gpio_get_level(MKEY_5) == 0))
        {
            return 5;
        }
    }

    if (gpio_get_level(MKEY_6) == 0)
    {
        system_delay_ms(100);
        if ((gpio_get_level(MKEY_6) == 0))
        {
            return 6;
        }
//        system_delay_ms(40);
//        while(gpio_get_level(KEY_6) == 0);system_delay_ms(40);return 6;
    }


//    if (gpio_get_level(A6) == 0)     // 摄像头 PCLK 引脚，已移除冲突
//    {
//        system_delay_ms(100);
//        if ((gpio_get_level(A6) == 0))
//        {
//            return 8;
//        }
//    }
//
//    if (gpio_get_level(A7) == 0)     // 摄像头引脚，已移除冲突
//    {
//        system_delay_ms(100);
//        if ((gpio_get_level(A7) == 0))
//        {
//            return 9;
//        }
//    }

//    if (gpio_get_level(KEY_7) == 0)
//    {
//        system_delay_ms(100);
//        if ((gpio_get_level(KEY_7) == 0))
//        {
//            return 7;
//        }
//    }

//    if (gpio_get_level(KEY_8) == 0)
//    {
//        system_delay_ms(100);
//        if ((gpio_get_level(KEY_8) == 0))
//        {
//            return 8;
//        }
//    }

    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief      菜单按键IO初始化，全部配置为上拉输入
//  @param      void
//  @return     void
//  @since      v1.0
//  Sample usage:
//-------------------------------------------------------------------------------------------------------------------
void my_key_init(void)
{
    gpio_init(MKEY_1 , GPI, 1, GPI_PULL_UP);
    gpio_init(MKEY_2 , GPI, 1, GPI_PULL_UP);
    gpio_init(MKEY_3 , GPI, 1, GPI_PULL_UP);
    gpio_init(MKEY_4 , GPI, 1, GPI_PULL_UP);
    gpio_init(MKEY_5 , GPI, 1, GPI_PULL_UP);
    gpio_init(MKEY_6 , GPI, 1, GPI_PULL_UP);
//    gpio_init(A6 , GPI, 1, GPI_PULL_UP);     // 摄像头 PCLK，已移除冲突
//    gpio_init(A7 , GPI, 1, GPI_PULL_UP);     // 摄像头引脚，已移除冲突
//    gpio_init(KEY_7 , GPI, 1, GPI_PULL_UP);
//    gpio_init(KEY_8 , GPI, 1, GPIO_INT_CONFIG);
}
