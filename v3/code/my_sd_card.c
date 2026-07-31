/*
 * Author: LiuRuiKai
 * Date: 2026-07-07
 *
 * my_sd_card.c
 *
 * SD 卡 SPI 驱动
 *
 * 移植说明：
 * 1. 初始化、卡类型识别、CID/CSD、单双扇区流程采用学长库逻辑。
 * 2. 保留本项目 PB12 片选和原有公开接口，菜单与启动自检无需改调用。
 * 3. 学长代码中可能无限等待的位置保留超时保护，避免坏卡导致整车卡死。
 */

#include "my_sd_card.h"

#define SD_CMD_TIMEOUT                 0x0000FFFFUL
#define SD_READY_TIMEOUT               0x00FFFFFFUL
#define SD_INIT_TIMEOUT                0x0000FFFEUL
#define SD_TOKEN_TIMEOUT               0x00FFFFFFUL

uint8 SD_Type = SD_TYPE_ERR;                                                   // 学长库卡类型状态

static sd_info_struct sd_card_info;
static uint8          sd_initialized = 0;
static uint8          sd_test_buffer[SD_BLOCK_SIZE];

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     SD 片选信号控制
//-------------------------------------------------------------------------------------------------------------------
static void sd_spi_cs_low (void) { gpio_low(SD_SPI_CS_PIN); }
static void sd_spi_cs_high(void) { gpio_high(SD_SPI_CS_PIN); }

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     硬件 SPI 收发一个字节
//-------------------------------------------------------------------------------------------------------------------
uint8 sd_spi_rw(uint8 data)
{
    uint8 rx = 0;
    spi_transfer_8bit(SD_SPI, &data, &rx, 1);
    return rx;
}

// 学长库函数名兼容，底层仍使用本项目硬件 SPI2。
uint8 sd_spiReadWrite(uint8 data)
{
    return sd_spi_rw(data);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     切换到初始化低速
//-------------------------------------------------------------------------------------------------------------------
void SdSpiSpeedLow(void)
{
    spi_init(SD_SPI, SPI_MODE0, SD_SPI_INIT_SPEED,
             SD_SPI_SCK_PIN, SD_SPI_MOSI_PIN, SD_SPI_MISO_PIN, SPI_CS_NULL);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     切换到正常工作高速
//-------------------------------------------------------------------------------------------------------------------
static void SdSpiSpeedHigh(void)
{
    spi_init(SD_SPI, SPI_MODE0, SD_SPI_DATA_SPEED,
             SD_SPI_SCK_PIN, SD_SPI_MOSI_PIN, SD_SPI_MISO_PIN, SPI_CS_NULL);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     取消片选并补充 8 个时钟
//-------------------------------------------------------------------------------------------------------------------
static void SD_DisSelect(void)
{
    sd_spi_cs_high();
    sd_spi_rw(0xFF);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     等待 SD 卡退出忙状态
// 返回参数     0=准备完成，1=超时
//-------------------------------------------------------------------------------------------------------------------
static uint8 SdWaitReady(void)
{
    uint32 timeout = SD_READY_TIMEOUT;
    do
    {
        if(sd_spi_rw(0xFF) == 0xFF) return 0;
    } while(--timeout);
    return 1;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     选择 SD 卡并等待其准备完成
//-------------------------------------------------------------------------------------------------------------------
static uint8 SdSelect(void)
{
    sd_spi_cs_low();
    if(SdWaitReady() == 0) return 0;
    SD_DisSelect();
    return 1;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     等待指定响应或数据令牌
//-------------------------------------------------------------------------------------------------------------------
static uint8 SdGetResponse(uint8 response, uint32 timeout)
{
    while(timeout--)
    {
        if(sd_spi_rw(0xFF) == response) return 0;
    }
    return 1;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     发送 SD 命令
// 备注信息     采用学长库“每条命令重新取消/选择卡”的流程；CMD12自动跳过一个填充字节。
//-------------------------------------------------------------------------------------------------------------------
static uint8 sd_send_cmd(uint8 cmd, uint32 arg, uint8 crc)
{
    uint8 response;
    uint8 retry;

    SD_DisSelect();
    if(SdSelect()) return MSD_RESPONSE_FAILURE;

    sd_spi_rw((uint8)(cmd | 0x40));
    sd_spi_rw((uint8)(arg >> 24));
    sd_spi_rw((uint8)(arg >> 16));
    sd_spi_rw((uint8)(arg >> 8));
    sd_spi_rw((uint8)arg);
    sd_spi_rw(crc);

    if(cmd == SD_CMD12) sd_spi_rw(0xFF);

    retry = 0x1F;
    do
    {
        response = sd_spi_rw(0xFF);
    } while((response & 0x80) && retry--);

    return response;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     接收一个数据块并跳过 CRC
//-------------------------------------------------------------------------------------------------------------------
static uint8 sd_receive_data(uint8 *buf, uint16 len)
{
    if(buf == NULL) return 1;
    if(SdGetResponse(SD_DATA_TOKEN_START, SD_TOKEN_TIMEOUT)) return 1;

    while(len--) *buf++ = sd_spi_rw(0xFF);
    sd_spi_rw(0xFF);
    sd_spi_rw(0xFF);
    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     发送一个 512 字节数据块或多扇区停止令牌
//-------------------------------------------------------------------------------------------------------------------
static uint8 sd_send_block_data(const uint8 *buf, uint8 token)
{
    uint16 i;
    uint8 response;

    if(SdWaitReady()) return 1;
    sd_spi_rw(token);

    if(token == SD_DATA_TOKEN_STOP) return 0;
    if(buf == NULL) return 1;

    for(i = 0; i < SD_BLOCK_SIZE; i++) sd_spi_rw(buf[i]);
    sd_spi_rw(0xFF);
    sd_spi_rw(0xFF);

    response = sd_spi_rw(0xFF);
    if((response & SD_DATA_RES_MASK) != SD_DATA_RES_ACCEPT) return 2;
    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     获取 CID（制造商等信息）
//-------------------------------------------------------------------------------------------------------------------
uint8 SdGetCID(uint8 *cid_data)
{
    uint8 result;
    if(!sd_initialized || cid_data == NULL) return 1;

    result = sd_send_cmd(SD_CMD10, 0, 0x01);
    if(result == 0) result = sd_receive_data(cid_data, 16);
    SD_DisSelect();
    return result ? 1 : 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     获取 CSD（容量和速度信息）
//-------------------------------------------------------------------------------------------------------------------
uint8 SdGetCSD(uint8 *csd_data)
{
    uint8 result;
    if(csd_data == NULL) return 1;

    result = sd_send_cmd(SD_CMD9, 0, 0x01);
    if(result == 0) result = sd_receive_data(csd_data, 16);
    SD_DisSelect();
    return result ? 1 : 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     根据 CSD 计算总扇区数
//-------------------------------------------------------------------------------------------------------------------
uint32 sd_GetSectorCount(void)
{
    uint8 csd[16];
    uint8 n;
    uint32 c_size;

    if(SdGetCSD(csd) != 0) return 0;

    if((csd[0] & 0xC0) == 0x40)                                                // CSD V2（SDHC）
    {
        c_size = ((uint32)(csd[7] & 0x3F) << 16)
               | ((uint32)csd[8] << 8)
               | (uint32)csd[9];
        return (c_size + 1) << 10;
    }

    n = (uint8)((csd[5] & 15)
              + ((csd[10] & 128) >> 7)
              + ((csd[9] & 3) << 1)
              + 2);
    c_size = (uint32)(csd[8] >> 6)
           + ((uint32)csd[7] << 2)
           + ((uint32)(csd[6] & 3) << 10)
           + 1;
    return c_size << (n - 9);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     SD 卡初始化
// 返回参数     0=成功，其他=失败
// 备注信息     支持学长库中的 SD V1、SD V2、SDHC 和 MMC；成功后切换到 10MHz。
//-------------------------------------------------------------------------------------------------------------------
uint8 sd_init(void)
{
    uint8 response = 0;
    uint8 buf[4];
    uint16 i;
    uint32 retry;

    sd_initialized = 0;
    SD_Type = SD_TYPE_ERR;
    sd_card_info.block_count = 0;

    gpio_init(SD_SPI_CS_PIN, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    SdSpiSpeedLow();

    sd_spi_cs_high();
    for(i = 0; i < 10; i++) sd_spi_rw(0xFF);                                   // 至少 80 个时钟

    retry = 20;
    do
    {
        response = sd_send_cmd(SD_CMD0, 0, 0x95);
    } while(response != SD_R1_IDLE && retry--);

    if(response == SD_R1_IDLE)
    {
        if(sd_send_cmd(SD_CMD8, 0x1AA, 0x87) == SD_R1_IDLE)                    // SD V2
        {
            for(i = 0; i < 4; i++) buf[i] = sd_spi_rw(0xFF);
            if(buf[2] == 0x01 && buf[3] == 0xAA)
            {
                retry = SD_INIT_TIMEOUT;
                do
                {
                    sd_send_cmd(SD_CMD55, 0, 0x01);
                    response = sd_send_cmd(SD_ACMD41, 0x40000000, 0x01);
                } while(response && retry--);

                if(retry && sd_send_cmd(SD_CMD58, 0, 0x01) == 0)
                {
                    for(i = 0; i < 4; i++) buf[i] = sd_spi_rw(0xFF);
                    SD_Type = (buf[0] & 0x40) ? SD_TYPE_V2HC : SD_TYPE_V2;
                }
            }
        }
        else                                                                    // SD V1 或 MMC
        {
            sd_send_cmd(SD_CMD55, 0, 0x01);
            response = sd_send_cmd(SD_ACMD41, 0, 0x01);
            retry = SD_INIT_TIMEOUT;

            if(response <= 1)
            {
                SD_Type = SD_TYPE_V1;
                do
                {
                    sd_send_cmd(SD_CMD55, 0, 0x01);
                    response = sd_send_cmd(SD_ACMD41, 0, 0x01);
                } while(response && retry--);
            }
            else
            {
                SD_Type = SD_TYPE_MMC;
                do
                {
                    response = sd_send_cmd(SD_CMD1, 0, 0x01);
                } while(response && retry--);
            }

            if(retry == 0 || sd_send_cmd(SD_CMD16, SD_BLOCK_SIZE, 0x01) != 0)
                SD_Type = SD_TYPE_ERR;
        }
    }

    SD_DisSelect();
    if(SD_Type == SD_TYPE_ERR)
    {
        SdSpiSpeedHigh();
        return response ? response : MSD_RESPONSE_FAILURE;
    }

    // 先标记初始化完成，容量读取接口才可与本地原有调用保持一致。
    sd_initialized = 1;
    sd_card_info.block_count = sd_GetSectorCount();
    SdSpiSpeedHigh();

    if(sd_card_info.block_count == 0)
    {
        sd_initialized = 0;
        SD_Type = SD_TYPE_ERR;
        return MSD_RESPONSE_FAILURE;
    }
    return MSD_RESPONSE_NO_ERROR;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     获取总扇区数（保留本地原接口）
//-------------------------------------------------------------------------------------------------------------------
uint32 sd_get_block_count(void)
{
    return sd_card_info.block_count;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     学长标准连续读取流程
//-------------------------------------------------------------------------------------------------------------------
static uint8 sd_read_disk_core(uint8 *buf, uint32 sector, uint32 count)
{
    uint8 result;
    uint32 i;

    if(!sd_initialized) return 1;
    if(buf == NULL || count == 0) return 2;
    if(SD_Type != SD_TYPE_V2HC) sector <<= 9;                                  // 非 SDHC 使用字节地址

    if(count == 1)
    {
        result = sd_send_cmd(SD_CMD17, sector, 0x01);
        if(result == 0) result = sd_receive_data(buf, SD_BLOCK_SIZE);
    }
    else
    {
        result = sd_send_cmd(SD_CMD18, sector, 0x01);                           // 只发送一次连续读命令
        if(result == 0)
        {
            for(i = 0; i < count && result == 0; i++)
            {
                result = sd_receive_data(buf, SD_BLOCK_SIZE);
                buf += SD_BLOCK_SIZE;
            }
        }
        sd_send_cmd(SD_CMD12, 0, 0x01);
    }

    SD_DisSelect();
    return result;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     学长标准连续写入流程
//-------------------------------------------------------------------------------------------------------------------
static uint8 sd_write_disk_core(const uint8 *buf, uint32 sector, uint32 count)
{
    uint8 result;
    uint32 i;

    if(!sd_initialized) return 1;
    if(buf == NULL || count == 0) return 2;
    if(SD_Type != SD_TYPE_V2HC) sector <<= 9;                                  // 非 SDHC 使用字节地址

    if(count == 1)
    {
        result = sd_send_cmd(SD_CMD24, sector, 0x01);
        if(result == 0) result = sd_send_block_data(buf, SD_DATA_TOKEN_START);
    }
    else
    {
        if(SD_Type != SD_TYPE_MMC)
        {
            sd_send_cmd(SD_CMD55, 0, 0x01);
            sd_send_cmd(SD_CMD23, count, 0x01);                                 // 预擦除，提高连续写稳定性
        }

        result = sd_send_cmd(SD_CMD25, sector, 0x01);                           // 只发送一次连续写命令
        if(result == 0)
        {
            for(i = 0; i < count && result == 0; i++)
            {
                result = sd_send_block_data(buf, SD_DATA_TOKEN_MULTI_WRITE);    // 每块使用 0xFC
                buf += SD_BLOCK_SIZE;
            }
            if(sd_send_block_data(NULL, SD_DATA_TOKEN_STOP) != 0 && result == 0)
                result = 1;                                                     // 全部完成后使用 0xFD 停止
        }
    }

    SD_DisSelect();
    return result;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     学长公开读接口
//-------------------------------------------------------------------------------------------------------------------
SDHCRES sd_ReadDisk(uint8 *buf, uint32 sector, uint8 count)
{
    return (SDHCRES)sd_read_disk_core(buf, sector, count);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     保留本地原有扇区读写接口，内部统一调用学长流程
//-------------------------------------------------------------------------------------------------------------------
uint8 sd_read_sector(uint8 *buf, uint32 sector, uint32 count)
{
    return sd_read_disk_core(buf, sector, count);
}

uint8 sd_write_sector(const uint8 *buf, uint32 sector, uint32 count)
{
    return sd_write_disk_core(buf, sector, count);
}

uint8 SD_read_sector_data(uint8 *buf, uint32 sector, uint32 count)
{
    return sd_read_disk_core(buf, sector, count);
}

uint8 SD_write_sector_data(uint8 *buf, uint32 sector, uint32 count)
{
    return sd_write_disk_core(buf, sector, count);
}

uint8 sd_WriteDisk(const uint8 *buf, uint32 sector, uint32 count)
{
    return sd_write_disk_core(buf, sector, count);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     SD 卡启动自检（保留本项目原有 OLED 提示）
//-------------------------------------------------------------------------------------------------------------------
void sd_boot_test(void)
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
        system_delay_ms(1500);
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
