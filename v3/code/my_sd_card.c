/*
 * Author: LiuRuiKai
 * Date: 2026-07-07
 *
 * my_sd_card.c
 *
 * SD 卡 SPI 驱动
 */
/*********************************************************************************************************************
* 接线定义：
*                   ------------------------------------
*                   模块管脚             单片机管脚
*                   CS                   查看 sd.h 中 SD_SPI_CS_PIN 宏定义
*                   SCK                  查看 sd.h 中 SD_SPI_SCK_PIN 宏定义
*                   MOSI                 查看 sd.h 中 SD_SPI_MOSI_PIN 宏定义
*                   MISO                 查看 sd.h 中 SD_SPI_MISO_PIN 宏定义
*                   VCC                  3.3V电源
*                   GND                  电源地
*                   注意：仅支持 SDHC 卡（2GB~32GB）
*                         SPI 通信使用硬件 SPI2 模式 0 (CPOL=0, CPHA=0)
*                         CS 由驱动内部手动管理（PB12）
*                   ------------------------------------
********************************************************************************************************************/

#include "my_sd_card.h"

static sd_info_struct            sd_card_info;                               // SD 卡信息结构体
static uint8                     sd_initialized = 0;                         // SD 卡初始化标志 0=未初始化 1=已初始化
static uint8                     sd_test_buffer[SD_BLOCK_SIZE];              // 启动自检读取缓冲区

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     SD 片选信号拉低
// 参数说明     void
// 返回参数     void
// 使用示例     sd_spi_cs_low();
// 备注信息     内部函数 用户无需调用
//-------------------------------------------------------------------------------------------------------------------
static void sd_spi_cs_low (void)  { gpio_low(SD_SPI_CS_PIN);  }

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     SD 片选信号拉高
// 参数说明     void
// 返回参数     void
// 使用示例     sd_spi_cs_high();
// 备注信息     内部函数 用户无需调用
//-------------------------------------------------------------------------------------------------------------------
static void sd_spi_cs_high(void)  { gpio_high(SD_SPI_CS_PIN); }

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     硬件 SPI 收发一个字节 (同时收发)
// 参数说明     data            要发送的数据
// 返回参数     uint8           接收到的数据
// 使用示例     rx = sd_spi_rw(0xFF);  // 发送 0xFF 并接收一字节
// 备注信息     底层调用 spi_transfer_8bit 实现全双工通信
//              此函数是 SD 卡所有 SPI 通信的基础接口
//-------------------------------------------------------------------------------------------------------------------
uint8 sd_spi_rw (uint8 data)
{
    uint8 rx;
    spi_transfer_8bit(SD_SPI, &data, &rx, 1);
    return rx;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     发送 SD 命令字 (CMD)
// 参数说明     cmd             命令号 (0~63)
// 参数说明     arg             命令参数 32 位
// 参数说明     crc             CRC 校验值 (SPI 模式下通常无效)
// 返回参数     uint8           SD 卡返回的 R1 响应
// 使用示例     res = sd_send_cmd(SD_CMD0, 0, 0x95);  // 发送 CMD0 复位命令
// 备注信息     命令格式: [01][cmd6bit] + arg32 + crc8
//              SPI 模式下 CRC 通常关闭 但 CMD0 和 CMD8 需要正确 CRC
//              此函数会自动等待 R1 响应最高位变化 (表示非忙)
//-------------------------------------------------------------------------------------------------------------------
static uint8 sd_send_cmd (uint8 cmd, uint32 arg, uint8 crc)
{
    uint8  res;
    uint32 timeout = 0xFFFF;

    sd_spi_rw(0xFF);                                                            // 发送前多发送一字节 保证 SPI 同步

    sd_spi_rw((uint8)(cmd | 0x40));                                             // 命令字节: [01][命令号6bit]
    sd_spi_rw((uint8)(arg >> 24));                                              // 参数字节 3 (高字节)
    sd_spi_rw((uint8)(arg >> 16));                                              // 参数字节 2
    sd_spi_rw((uint8)(arg >> 8));                                               // 参数字节 1
    sd_spi_rw((uint8)(arg));                                                    // 参数字节 0 (低字节)
    sd_spi_rw(crc);                                                             // CRC 校验字节

    do {
        res = sd_spi_rw(0xFF);                                                  // 循环读取 等待 R1 响应
    } while((res & 0x80) && --timeout);                                         // 最高位为 1 表示忙 继续等待

    return res;                                                                 // 返回 R1 响应字节
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     发送 SD 卡应用命令 (ACMD)
// 参数说明     cmd             应用命令号
// 参数说明     arg             命令参数 32 位
// 返回参数     uint8           SD 卡返回的 R1 响应
// 使用示例     res = sd_send_acmd(SD_ACMD41, 0x40000000);
// 备注信息     应用命令需要先发送 CMD55 前缀
//              只有当 CMD55 返回空闲状态 (R1 <= 1) 时才继续执行 ACMD
//-------------------------------------------------------------------------------------------------------------------
static uint8 sd_send_acmd (uint8 cmd, uint32 arg)
{
    uint8 res = sd_send_cmd(SD_CMD55, 0, 0x00);                                 // 先发 CMD55 前缀
    if(res > 1) return res;                                                     // CMD55 返回错误直接返回
    return sd_send_cmd(cmd, arg, 0x00);                                         // 再发实际应用命令
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     等待 SD 卡返回指定令牌
// 参数说明     token           期望接收到的令牌字节值
// 参数说明     timeout         超时计数值
// 返回参数     uint8           0=成功 收到令牌  1=超时 未收到令牌
// 使用示例     if(sd_wait_token(SD_DATA_TOKEN_START, 0xFFFF)) { /* 超时 */ }
// 备注信息     用于读取数据前的起始令牌等待或写入完成等待
//-------------------------------------------------------------------------------------------------------------------
static uint8 sd_wait_token (uint8 token, uint32 timeout)
{
    uint8 res;
    do {
        res = sd_spi_rw(0xFF);
    } while(res != token && --timeout);                                         // 收到指定令牌 或 超时 则退出
    return (timeout == 0) ? 1 : 0;                                              // 超时返回 1 成功返回 0
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     SD 卡初始化 仅支持 SDHC 卡 (2GB~32GB)
// 参数说明     void
// 返回参数     uint8           0 表示初始化成功
//                              1: CMD0 复位失败
//                              2: CMD8 回应失败 (不支持 V2.0)
//                              3: CMD8 电压不匹配 (非 3.3V)
//                              4: ACMD41 初始化超时
//                              5: CMD58 读取 OCR 失败
//                              6: 非 SDHC 卡 (CCS=0)
//                              7: CMD9 读取 CSD 失败
//                              8: 等待数据起始令牌超时
// 使用示例     res = sd_init();
//             if(0 == res) { /* 初始化成功 */ }
// 备注信息     初始化流程:
//              1. 初始化硬件 SPI (SPI_MODE0, 18MHz)
//              2. 上电延时 (发送 >=74 个时钟脉冲)
//              3. 发送 CMD0 复位卡到空闲状态
//              4. 发送 CMD8 检测 SD V2.0 和电压
//              5. 循环发送 ACMD41 等待初始化完成
//              6. 发送 CMD58 读取 OCR 验证 SDHC
//              7. 发送 CMD9 读取 CSD 获取容量信息
//-------------------------------------------------------------------------------------------------------------------
uint8 sd_init (void)
{
    uint8  res;
    uint8  ocr_buf[4];
    uint32 timeout;

    // 1. 初始化硬件 SPI2 和 GPIO。CS 不交给 SPI 外设，由本驱动手动控制。
    spi_init(SD_SPI, SPI_MODE0, SD_SPI_INIT_SPEED,
             SD_SPI_SCK_PIN, SD_SPI_MOSI_PIN, SD_SPI_MISO_PIN, SPI_CS_NULL);
    gpio_init(SD_SPI_CS_PIN, GPO, GPIO_HIGH, GPO_PUSH_PULL);                    // CS 引脚单独初始化并默认拉高

    // 2. 上电延时: CS 拉高, 发送 >=74 个时钟脉冲让卡进入 SPI 模式
    sd_spi_cs_high();                                                           // CS = 高 (未选中)
    for(uint8 i = 0; i < 10; i++)
        sd_spi_rw(0xFF);                                                        // 发送 80 个时钟脉冲 (>74)
    system_delay_ms(1);                                                                // 等待 SD 卡上电稳定

    // 3. CMD0: 复位 SD 卡到空闲状态
    sd_spi_cs_low();                                                            // CS = 低 (选中 SD 卡)
    res = sd_send_cmd(SD_CMD0, 0, 0x95);
    if(res != SD_R1_IDLE)
    {
        sd_spi_cs_high();
        return 1;                                                               // CMD0 失败
    }

    // 4. CMD8: 检测 SD 卡版本和电压 (2.7V~3.6V)
    res = sd_send_cmd(SD_CMD8, 0x1AA, 0x87);
    if(res != SD_R1_IDLE)
    {
        sd_spi_cs_high();
        return 2;                                                               // 不是 SD V2.0 卡
    }

    for(uint8 i = 0; i < 4; i++)
        ocr_buf[i] = sd_spi_rw(0xFF);                                           // 读取 CMD8 的 4 字节回应
    if(ocr_buf[2] != 0x01 || ocr_buf[3] != 0xAA)
    {
        sd_spi_cs_high();
        return 3;                                                               // 电压不匹配
    }

    // 5. ACMD41: 循环发送 等待卡内部初始化
    timeout = 0xFFFF;
    do {
        res = sd_send_acmd(SD_ACMD41, 0x40000000);                              // HCS=1 表示支持 SDHC
    } while(res == SD_R1_IDLE && --timeout);
    if(timeout == 0)
    {
        sd_spi_cs_high();
        return 4;                                                               // ACMD41 超时
    }

    // 6. CMD58 读取 OCR 寄存器 验证 CCS 位 (SDHC)
    res = sd_send_cmd(SD_CMD58, 0, 0x00);
    if(res != 0x00)
    {
        sd_spi_cs_high();
        return 5;                                                               // CMD58 失败
    }

    for(uint8 i = 0; i < 4; i++)
        ocr_buf[i] = sd_spi_rw(0xFF);                                           // 读取 OCR 的 4 字节

    if(!(ocr_buf[0] & 0x40))                                                    // CCS 位 (bit30) 为 1 表示 SDHC
    {
        sd_spi_cs_high();
        return 6;                                                               // 不是 SDHC 卡
    }

    // 7. CMD9 读取 CSD 寄存器 获取容量
    uint8 csd[16];
    res = sd_send_cmd(9, 0, 0x00);                                              // CMD9: SEND_CSD
    if(res != 0x00)
    {
        sd_spi_cs_high();
        return 7;                                                               // CMD9 失败
    }

    if(sd_wait_token(SD_DATA_TOKEN_START, 0xFFFF))
    {
        sd_spi_cs_high();
        return 8;                                                               // 等待数据令牌超时
    }

    for(uint8 i = 0; i < 16; i++)
        csd[i] = sd_spi_rw(0xFF);                                               // 读取 16 字节 CSD 数据
    sd_spi_rw(0xFF); sd_spi_rw(0xFF);                                           // 跳过 2 字节 CRC

    // CSD v2.0 格式: C_SIZE 在 bit[69:48] (即 csd[7]低6位 + csd[8] + csd[9])
    uint32 c_size = ((uint32)(csd[7] & 0x3F) << 16)                             // csd[7] 低 6 位
                  | ((uint32)csd[8] << 8)                                       // csd[8] 全部 8 位
                  | ((uint32)csd[9]);                                           // csd[9] 全部 8 位
    sd_card_info.block_count = (c_size + 1) * 1024;                             // 容量 = (C_SIZE+1) * 512KB / 512B

    sd_spi_cs_high();                                                           // 取消片选
    // 卡进入传输状态后切换到高速时钟。重新初始化期间 CS 必须保持高电平。
    spi_init(SD_SPI, SPI_MODE0, SD_SPI_DATA_SPEED,
             SD_SPI_SCK_PIN, SD_SPI_MOSI_PIN, SD_SPI_MISO_PIN, SPI_CS_NULL);
    sd_initialized = 1;                                                         // 标记初始化成功
    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介      获取 SD 卡总扇区数
// 参数说明     void
// 返回参数     uint32          SD 卡总扇区数 (每个扇区 512 字节)
// 使用示例     block_count = sd_get_block_count();
// 备注信息     必须在 sd_init 成功后才能调用 否则返回未初始化的值
//              容量(字节) = 扇区数 * 512
//-------------------------------------------------------------------------------------------------------------------
uint32 sd_get_block_count (void)
{
    return sd_card_info.block_count;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介      SD 卡启动自检
// 参数说明     void
// 返回参数     void
// 使用示例     sd_boot_test();
// 备注信息     初始化 SD 卡并只读 0 号扇区，不修改卡内数据；失败时提示后继续启动
//-------------------------------------------------------------------------------------------------------------------
void sd_boot_test (void)
{
    uint8 result;

    oled_clear();
    oled_show_string(0, 0, "SD init...");

    result = sd_init();
    if(result != 0)
    {
        oled_clear();
        oled_show_string(0, 0, "SD init FAIL");
        oled_show_string(0, 1, "skip SD");
        system_delay_ms(1500);  // 不影响巡线，提示后继续
        return;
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
        oled_show_string(0, 1, "skip SD");
    }
    system_delay_ms(1500);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介      读取 SD 卡扇区数据
// 参数说明     buf             数据存储缓冲区 每个扇区需要 512 字节空间
// 参数说明     sector          起始扇区号 (从 0 开始)
// 参数说明     count           要读取的扇区个数 (1 个起)
// 返回参数     uint8           0 表示读取成功
//                              1: SD 卡未初始化
//                              2: 缓冲区指针为空
//                              3: 发送命令字失败
//                              4: 等待数据起始令牌超时
// 使用示例     uint8 buf[512];
//             sd_read_sector(buf, 0, 1);  // 读取扇区 0
// 备注信息     count 为 1 时使用 CMD17 单扇区读取
//             count 大于 1 时使用 CMD18 多扇区读取 读取完成后发 CMD12 停止
//             每个扇区读取后附带 2 字节 CRC 自动跳过
//-------------------------------------------------------------------------------------------------------------------
uint8 sd_read_sector (uint8 *buf, uint32 sector, uint32 count)
{
    uint8  res;
    uint32 i;

    if(!sd_initialized) return 1;                                               // 未初始化
    if(buf == NULL)      return 2;                                               // 空指针

    sd_spi_cs_low();                                                            // 选中 SD 卡

    for(i = 0; i < count; i++)
    {
        // 单扇区用 CMD17 多扇区用 CMD18
        res = sd_send_cmd(count == 1 ? SD_CMD17 : SD_CMD18, sector + i, 0x00);
        if(res != 0x00)
        {
            sd_spi_cs_high();
            return 3;                                                           // 命令失败
        }

        if(sd_wait_token(SD_DATA_TOKEN_START, 0xFFFF))
        {
            sd_spi_cs_high();
            return 4;                                                           // 等待数据令牌超时
        }

        for(uint16 j = 0; j < SD_BLOCK_SIZE; j++)
            *buf++ = sd_spi_rw(0xFF);                                           // 读取 512 字节扇区数据

        sd_spi_rw(0xFF); sd_spi_rw(0xFF);                                       // 跳过 2 字节 CRC
    }

    if(count > 1)
        sd_send_cmd(SD_CMD12, 0, 0x00);                                         // 多扇区读: 发送 CMD12 停止传输

    sd_spi_cs_high();                                                           // 取消片选
    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介      写入 SD 卡扇区数据
// 参数说明     buf             要写入的数据缓冲区 每个扇区需要 512 字节空间
// 参数说明     sector          起始扇区号 (从 0 开始)
// 参数说明     count           要写入的扇区个数 (1 个起)
// 返回参数     uint8           0 表示写入成功
//                              1: SD 卡未初始化
//                              2: 缓冲区指针为空
//                              3: 发送写命令失败
//                              4: 写入响应错误 (写入被拒绝)
//                              5: 写入完成等待超时 (卡处于忙状态)
// 使用示例     uint8 buf[512];
//             memset(buf, 0, 512);
//             sd_write_sector(buf, 0, 1);  // 将扇区 0 写满 0
// 备注信息     count 为 1 时使用 CMD24 单扇区写入
//             count 大于 1 时使用 CMD25 多扇区写入
//             写之前预留 1 字节空闲时钟 + 数据起始令牌
//             写之后等待写入响应和忙状态结束
//             写入扇区 0 会破坏 MBR 分区表 请谨慎使用
//-------------------------------------------------------------------------------------------------------------------
uint8 sd_write_sector (const uint8 *buf, uint32 sector, uint32 count)
{
    uint8  res;
    uint32 i;
    uint32 timeout;

    if(!sd_initialized) return 1;                                               // 未初始化
    if(buf == NULL)     return 2;                                               // 空指针

    sd_spi_cs_low();                                                            // 选中 SD 卡

    for(i = 0; i < count; i++)
    {
        // 单扇区用 CMD24 多扇区用 CMD25
        res = sd_send_cmd(count == 1 ? SD_CMD24 : SD_CMD25, sector + i, 0x00);
        if(res != 0x00)
        {
            sd_spi_cs_high();
            return 3;                                                           // 写命令失败
        }

        sd_spi_rw(0xFF);                                                        // 预留一个空闲时钟
        sd_spi_rw(count == 1 ? SD_DATA_TOKEN_START : SD_DATA_TOKEN_STOP);       // 发送数据起始/停止令牌

        for(uint16 j = 0; j < SD_BLOCK_SIZE; j++)
            sd_spi_rw(*buf++);                                                  // 写入 512 字节扇区数据

        sd_spi_rw(0xFF); sd_spi_rw(0xFF);                                       // 发送 2 字节伪 CRC

        res = sd_spi_rw(0xFF);                                                  // 读取写入响应
        if((res & SD_DATA_RES_MASK) != SD_DATA_RES_ACCEPT)
        {
            sd_spi_cs_high();
            return 4;                                                           // 写入响应错误
        }

        timeout = 0xFFFFFF;
        while(sd_spi_rw(0xFF) == 0x00 && --timeout);                            // 等待卡退出忙状态 (返回非0)
        if(timeout == 0)
        {
            sd_spi_cs_high();
            return 5;                                                           // 忙状态超时
        }
    }

    if(count > 1)
    {
        sd_spi_rw(SD_DATA_TOKEN_START);                                         // 多扇区写: 发送停止传输令牌
        sd_spi_rw(0xFF);                                                        // 一个空闲时钟
    }

    sd_spi_cs_high();                                                           // 取消片选
    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介      兼容旧移植模块的 SD 读取接口
//-------------------------------------------------------------------------------------------------------------------
uint8 SD_read_sector_data(uint8 *buf, uint32 sector, uint32 count)
{
    return sd_read_sector(buf, sector, count);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介      兼容旧移植模块的 SD 写入接口
//-------------------------------------------------------------------------------------------------------------------
uint8 sd_WriteDisk(const uint8 *buf, uint32 sector, uint32 count)
{
    return sd_write_sector(buf, sector, count);
}
