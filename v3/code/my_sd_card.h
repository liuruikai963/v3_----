/*
 * Author: LiuRuiKai
 * Date: 2026-07-07
 *
 * my_sd_card.h
 */
/*********************************************************************************************************************
* 接线定义：
*                   ------------------------------------
*                   模块管脚             单片机管脚
*                   CS                   PB12
*                   SCK                  PB13
*                   MOSI                 PB15
*                   MISO                 PB14
*                   VCC                  3.3V电源
*                   GND                  电源地
*                   注意：
*                   1. 支持 MMC、SD V1、SD V2 和 SDHC
*                   2. 使用硬件 SPI2，提高 SD 卡读写速度
*                   3. 可与 IMU660RA 同时使用，无引脚冲突
*                   4. CS 由驱动内部手动管理
*                   ------------------------------------
********************************************************************************************************************/

#ifndef CODE_SD_H_
#define CODE_SD_H_

#include "zf_common_headfile.h"
#include "zf_driver_spi.h"
#include "zf_driver_gpio.h"

//=================================================== SD 卡 SPI 配置 ==================================================
// 保留本车原有接线：SD 使用硬件 SPI2，CS 仍为 PB12，不采用学长代码中的 D9。
#define SD_SPI                         (SPI_2)
#define SD_SPI_INIT_SPEED              (400 * 1000)                             // 初始化阶段不超过 400kHz
#define SD_SPI_DATA_SPEED              (10 * 1000 * 1000)                       // 学长稳定版本的高速时钟 10MHz
#define SD_SPI_SCK_PIN                 (SPI2_MAP0_SCK_B13)
#define SD_SPI_MOSI_PIN                (SPI2_MAP0_MOSI_B15)
#define SD_SPI_MISO_PIN                (SPI2_MAP0_MISO_B14)
#define SD_SPI_CS_PIN                  (B12)

// 学长库命名兼容：新移植代码和原有代码可使用同一组引脚配置。
#define SD_SPI_NUM                     SD_SPI
#define SD_SCLK                        SD_SPI_SCK_PIN
#define SD_MOSI                        SD_SPI_MOSI_PIN
#define SD_MISO                        SD_SPI_MISO_PIN
#define SD_CS                          SD_SPI_CS_PIN
#define SPI_LOW_SPEED                  SD_SPI_INIT_SPEED
#define SPI_HIGH_SPEED                 SD_SPI_DATA_SPEED

//=================================================== SD 卡类型定义 ==================================================
#define SD_TYPE_ERR                    0x00
#define SD_TYPE_MMC                    0x01
#define SD_TYPE_V1                     0x02
#define SD_TYPE_V2                     0x04
#define SD_TYPE_V2HC                   0x06

//=================================================== SD 卡命令定义 ==================================================
#define SD_CMD0                         0
#define SD_CMD1                         1
#define SD_CMD8                         8
#define SD_CMD9                         9
#define SD_CMD10                        10
#define SD_CMD12                        12
#define SD_CMD16                        16
#define SD_CMD17                        17
#define SD_CMD18                        18
#define SD_CMD23                        23
#define SD_CMD24                        24
#define SD_CMD25                        25
#define SD_ACMD41                       41
#define SD_CMD55                        55
#define SD_CMD58                        58
#define SD_CMD59                        59

// 学长库命令名兼容。
#define CMD0                            SD_CMD0
#define CMD1                            SD_CMD1
#define CMD8                            SD_CMD8
#define CMD9                            SD_CMD9
#define CMD10                           SD_CMD10
#define CMD12                           SD_CMD12
#define CMD16                           SD_CMD16
#define CMD17                           SD_CMD17
#define CMD18                           SD_CMD18
#define CMD23                           SD_CMD23
#define CMD24                           SD_CMD24
#define CMD25                           SD_CMD25
#define CMD41                           SD_ACMD41
#define CMD55                           SD_CMD55
#define CMD58                           SD_CMD58
#define CMD59                           SD_CMD59

//=================================================== SD 卡通信常量 ==================================================
#define SD_BLOCK_SIZE                   512
#define SD_R1_IDLE                      0x01
#define SD_DATA_TOKEN_START             0xFE                                    // 单扇区/读取数据起始令牌
#define SD_DATA_TOKEN_MULTI_WRITE       0xFC                                    // 多扇区写入每块数据的起始令牌
#define SD_DATA_TOKEN_STOP              0xFD                                    // 多扇区写入停止令牌
#define SD_DATA_RES_MASK                0x1F
#define SD_DATA_RES_ACCEPT              0x05

typedef enum
{
    MSD_RESPONSE_NO_ERROR   = 0x00,
    MSD_IN_IDLE_STATE       = 0x01,
    MSD_ERASE_RESET         = 0x02,
    MSD_ILLEGAL_COMMAND     = 0x04,
    MSD_COM_CRC_ERROR       = 0x08,
    MSD_ERASE_SEQUENCE_ERROR= 0x10,
    ADDRESS_ERROR           = 0x20,
    MSD_PARAMETER_ERROR     = 0x40,
    MSD_OTHER_ERROR         = 0xAA,
    MSD_RESPONSE_FAILURE    = 0xFF
} SDHCRES;

typedef struct
{
    uint32 block_count;                                                         // 总扇区数，每扇区 512 字节
} sd_info_struct;

extern uint8 SD_Type;                                                           // 当前卡类型，取值为 SD_TYPE_xxx

//=================================================== 本地原有公开接口 ================================================
uint8   sd_init                 (void);
uint32  sd_get_block_count      (void);
void    sd_boot_test            (void);
uint8   sd_read_sector          (uint8 *buf, uint32 sector, uint32 count);
uint8   sd_write_sector         (const uint8 *buf, uint32 sector, uint32 count);
uint8   SD_read_sector_data     (uint8 *buf, uint32 sector, uint32 count);
uint8   SD_write_sector_data    (uint8 *buf, uint32 sector, uint32 count);
uint8   sd_WriteDisk            (const uint8 *buf, uint32 sector, uint32 count);
uint8   sd_spi_rw               (uint8 data);

//=================================================== 学长库新增兼容接口 ==============================================
void    SdSpiSpeedLow           (void);
uint8   sd_spiReadWrite         (uint8 data);
uint8   SdGetCID                (uint8 *cid_data);
uint8   SdGetCSD                (uint8 *csd_data);
uint32  sd_GetSectorCount       (void);
SDHCRES sd_ReadDisk             (uint8 *buf, uint32 sector, uint8 count);

#endif /* CODE_SD_H_ */
