/*
 * board_config.h
 *
 * 板级引脚配置（两套硬件方案切换）
 *
 * 通过顶部 BOARD_VER_A / BOARD_VER_B 宏选择当前使用的引脚配置：
 *   - 第一套（胡子晨板子）：BOARD_VER_A = 1
 *   - 第二套（裸片专用）  ：BOARD_VER_B = 1
 *
 * 集中管理 4 个外设的引脚：OLED / SD 卡 / IMU660RA / 按键(KEY)。
 * 切换配置只需修改上面的开关宏后重新编译，无需改动各外设驱动文件。
 */

#ifndef CODE_BOARD_CONFIG_H_
#define CODE_BOARD_CONFIG_H_

#include "board_config.h"
#include "zf_common_headfile.h"

// ═══════════════════ 套别切换开关（二选一置 1） ═══════════════════
#define BOARD_VER_A     1       // 第一套：胡子晨板子
#define BOARD_VER_B     0       // 第二套：裸片专用

// ═══════════════════ OLED（软件 SPI） ═══════════════════
#if BOARD_VER_A
#define BOARD_OLED_D0_PIN       (D14)   // 软件 SPI SCK 引脚
#define BOARD_OLED_D1_PIN       (D13)   // 软件 SPI MOSI 引脚
#else
#define BOARD_OLED_D0_PIN       (B1)    // 软件 SPI SCK 引脚
#define BOARD_OLED_D1_PIN       (B0)    // 软件 SPI MOSI 引脚
#endif

#if BOARD_VER_A
#define BOARD_OLED_RES_PIN      (D12)   // OLED RES
#define BOARD_OLED_CS_PIN       (D10)   // OLED CS
#define BOARD_OLED_DC_PIN       (D11)   // OLED DC
#else
#define BOARD_OLED_RES_PIN      (C5)    // OLED RES
#define BOARD_OLED_CS_PIN       (A7)    // OLED CS
#define BOARD_OLED_DC_PIN       (C4)    // OLED DC
#endif

// ═══════════════════ SD 卡（硬件 SPI） ═══════════════════
#if BOARD_VER_A
#define BOARD_SD_SPI            (SPI_1)
#define BOARD_SD_SCK_PIN        (SPI1_MAP1_SCK_B3)
#define BOARD_SD_MOSI_PIN       (SPI1_MAP1_MOSI_B5)
#define BOARD_SD_MISO_PIN       (SPI1_MAP1_MISO_B4)
#define BOARD_SD_CS_PIN         (C10)
#elif BOARD_VER_B
#define BOARD_SD_SPI            (SPI_2)
#define BOARD_SD_SCK_PIN        (SPI2_MAP0_SCK_B13)
#define BOARD_SD_MOSI_PIN       (SPI2_MAP0_MOSI_B15)
#define BOARD_SD_MISO_PIN       (SPI2_MAP0_MISO_B14)
#define BOARD_SD_CS_PIN         (B12)
#else
#error "board_config.h: 必须将 BOARD_VER_A 或 BOARD_VER_B 置为 1"
#endif

// ═══════════════════ IMU660RA（硬件 SPI） ═══════════════════
#if BOARD_VER_A
#define BOARD_IMU_SPI           (SPI_2)
#define BOARD_IMU_SPC_PIN       (SPI2_MAP0_SCK_B13)
#define BOARD_IMU_SDI_PIN       (SPI2_MAP0_MOSI_B15)
#define BOARD_IMU_SDO_PIN       (SPI2_MAP0_MISO_B14)
#define BOARD_IMU_CS_PIN        (D8)
#elif BOARD_VER_B
#define BOARD_IMU_SPI           (SPI_3)
#define BOARD_IMU_SPC_PIN       (SPI3_MAP0_SCK_B3)
#define BOARD_IMU_SDI_PIN       (SPI3_MAP0_MOSI_B5)
#define BOARD_IMU_SDO_PIN       (SPI3_MAP0_MISO_B4)
#define BOARD_IMU_CS_PIN        (C10)
#else
#error "board_config.h: 必须将 BOARD_VER_A 或 BOARD_VER_B 置为 1"
#endif

// ═══════════════════ 按键 KEY ═══════════════════
#if BOARD_VER_A
#define BOARD_KEY_1     E1      // K1 up
#define BOARD_KEY_2     E2      // K2 down
#define BOARD_KEY_3     E3      // K3 add
#define BOARD_KEY_4     E6      // K4 sub
#define BOARD_KEY_5     E5      // K5 enter
#define BOARD_KEY_6     E4      // K6 leave
#elif BOARD_VER_B
#define BOARD_KEY_1     E3      // K1 up
#define BOARD_KEY_2     E5      // K2 down
#define BOARD_KEY_3     E6      // K3 add
#define BOARD_KEY_4     E4      // K4 sub
#define BOARD_KEY_5     E2      // K5 enter
#define BOARD_KEY_6     C13     // K6 leave
#else
#error "board_config.h: 必须将 BOARD_VER_A 或 BOARD_VER_B 置为 1"
#endif

// ═══════════════════ 蜂鸣器 BUZZER（有源，高电平触发） ═══════════════════
#if BOARD_VER_A
#define BOARD_BUZZER_PIN        (E0)    // 第一套：PE0
#else
#define BOARD_BUZZER_PIN        (E13)   // 第二套：PE13
#endif

#endif /* CODE_BOARD_CONFIG_H_ */
