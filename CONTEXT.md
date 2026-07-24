# 项目对话上下文 —— 智能车巡线系统

> 最后一次更新：2026-07-24
> **提示**：每次重大修改后请在本文件末尾追加记录（日期 + 改了什么 + 原因），便于后续追溯。

---

## 1. 硬件引脚布局

| 功能 | UART | TX | RX | 波特率 | 备注 |
|---|---|---|---|---|---|
| **Debug** | UART3 | B10 | B11 | 115200 | WCH-LINK |
| **图像下载** | UART8 | C4 | C5 | 921600 | WCH-LINK USB |
| 山外上位机 | UART4 | B0 | B1 | 115200 | 电机数据上报 |
| 摄像头 (MT9V03X) | DVP | A9,A10,C8,C9,C11,B6,B8,B9 | — | — | A6(PCLK),A5(VSYNC),A4(HSYNC) |
| OLED | I2C | — | — | — | — |
| SD卡 | SPI2 | PB15(MOSI),PB14(MISO),PB13(SCK),PB12(CS) | — | — | 8GB SDHC |
| ToF模块 | EXTI | A13 | — | — | 中断预留，未启用 |
| A14 | — | — | — | — | 空闲可用 |

### UART 分配原则
- UART3 被 Debug 占用
- ANO 协议（ano.c）若启用需避开 UART3，换到其他 UART（如 UART8 C4/C5）
- 下载功能使用 UART8 C4/C5，通过 WCH-LINK USB 连 PC

---

## 2. 文件改动清单

### 新建文件
| 文件 | 说明 |
|---|---|
| `v3/code/sd_recorder.c/h` | SD卡图像录制模块（原始扇区写入，从 1024 扇区开始） |
| `v3/code/uart_downloader.c/h` | UART8 C4/C5 @ 921600 图像下载 |
| `host_computer/scripts/sd_download_receiver.py` | PC 端串口接收还原 BMP |
| `host_computer/download.bat` | 双击启动下载工具 |
| `host_computer/algorithms/mycar_algorithm.py` | 精简版寻线算法（与 MCU 一致） |

### 修改文件
| 文件 | 改动 |
|---|---|
| `libraries/zf_common/zf_common_debug.h` | Debug 从 UART8→UART3 B10/B11 |
| `v3/user/src/isr.c` | Debug 中断从 UART8 移到 USART3 |
| `v3/user/src/main.c` | 集成 recorder_init + recorder_save_frame |
| `v3/code/my_menu_demo.c/h` | 新增 Photo Record + Download 菜单 |
| `v3/code/sd_recorder.h` | 导出 RECORDER_MAGIC 供 downloader 使用 |
| `host_computer/main.py` | 导入 MyCar + 算法切换下拉框 + 动态控制分界线 |
| `host_computer/algorithms/__init__.py` | 注册 MyCarLineFitAlgorithm |

### 备份文件
| 文件 | 说明 |
|---|---|
| `codex_backups/20260720_before_realtime_safety/` | 改动前的旧版本备份 |

---

## 3. 算法说明

### Motion Control.c（精简版，约 300 行）
处理流程：
1. **3×3 均值滤波** → 去噪
2. **全局 Otsu** → 单阈值二值化（不分块）
3. **中心向两侧寻线** → 每行从 col=94 向左/右找白→黑跳变
4. **中线 = (左+右)/2** → 丢失行用上一行值
5. **近处 40 行平均偏差** → 一阶低通滤波（系数 0.3）
6. **P 控转向 + 陀螺阻尼** → `steer = k*dev - 0.08*gyro_z`
7. **坡道补偿** → pitch>5° +15, pitch<-5° -10
8. **弯道减速 + 丢线停车**

### 上位机算法
- **PVC 原始算法**（CarLineFitAlgorithm）：完整版，分块 Otsu + 复杂寻线 + 十字路口检测
- **MyCar 精简算法**（MyCarLineFitAlgorithm）：与 MCU 精简版逻辑一致

上位机左侧「图像」区域有算法切换下拉框，切换后自动重置并刷新。

---

## 4. 图像录制与下载流程

### 录制
1. MCU OLED 菜单 → **Photo Record** → 按 Enter 开始 → 跑一圈 → 按 Enter 停止
2. Photo Record 页面是独立循环（不依赖 main 循环），内部自行处理帧和喂狗
3. 降帧率：每 10 帧存 1 帧（约 5fps）
4. SD 卡存储从扇区 1024 开始，首扇区为页头（magic + frame_count + 宽高）

### 下载
1. WCH-LINK USB 线连电脑
2. MCU OLED → **Download** → 按 Enter 发送
3. PC 双击 `D:\MRS\host_computer\download.bat`
4. 填串口号（设备管理器查看）→ 波特率默认 921600
5. 输入命名标记 → 点「开始接收」
6. 文件自动保存到 `D:\MRS\host_computer\sd_frames\{时间}_{命名}\`
7. 完成后点「用上位机打开」→ 上位机加载回放

### 传输时间
- 20帧 @ 921600 ≈ 5秒
- 150帧 @ 921600 ≈ 40秒

---

## 5. OLED 菜单结构

```
首页:
├─ Speed Tune   → Cruise / KSteer / Slow / Save Flash
├─ Data         → deviation / gyroZ / M1_PWM / M2_PWM（动态刷新）
├─ Camera       → 实时预览（Leave 退出后重新 init 摄像头恢复状态）
├─ Photo Record → Enter 切换录/停，Leave 退出
├─ Download     → 显示帧数 → Enter 开始发送 → 进度条 → 完成
├─ Motor Test   → 按键控制左右电机正反转（独立于巡线）
└─ Steer Test   → 强制偏差 +/−20，验证转向方向（Exp/Act 对比）
```

---

## 6. 可调参数（OLED 菜单 / Flash 持久化）

| 参数 | 变量 | 默认值 | 范围 | 说明 |
|---|---|---|---|---|---|
| 巡航速度 | g_mc_cruise_speed | 13 | 0~100 | 直道基础占空比 |
| 转向 P | g_mc_k_steer | 0.25 | 0.01~2.0 | 偏差→转向力放大倍数 |
| 弯道减速比例 | g_mc_curve_slow | 20 | 0~100 | base -= abs(dev)×Slow/100 |
| 近处行数 | g_mc_near_rows | 55 | 5~120 | 算偏差用底部多少行中线 |

---

## 6b. 转向控制公式

```c
// 第 352-355 行
steer = g_k_steer * dev - MC_K_DAMP * gyro_z;
left  = base + steer;   // 偏左→left更快→右转修正
right = base - steer;
```

- K_DAMP = 0.04（减半，减少过弯推头）
- 上限全部限制在 ±35

---

## 7. 丢线停车逻辑（2026-07-24 调整）

```
valid_count → 全图左右都真实找到的行数
g_line_valid = (valid_count >= 120/6 = 20) → 否则停车

停车：mc_steering_control() 中 base_speed = 0
```

旧阈值 H/4=30，弯道半边出画面易误停车。改 H/6=20 后更宽容。

---

## 8. 本会话改动记录 (2026-07-24)

| 改动 | 文件 | 详情 |
|---|---|---|
| 添加 g_mc_near_rows 可调参数 | config.h/c, Motion Control.h/c, flash.c, my_menu_demo.c | OLED 菜单 + Flash 持久化 |
| 转向方向修正 | Motion Control.c | left = base + steer, right = base - steer |
| D 项符号修正 | Motion Control.c | `- D×gyro_z` → 阻尼正确 |
| 弯道减速平滑化 | Motion Control.c | base -= abs(dev)×Slow/100 |
| K_DAMP 减半 | Motion Control.c | 0.08 → 0.04 |
| MCU 上限限幅 ±35 | Motion Control.c | base/left/right 全部 clamp 到 ±35 |
| 丢线阈值放宽 | Motion Control.c | H/4 → H/6 |
| 偏差滤波加快 | Motion Control.c | 0.7/0.3 → 0.5/0.5 |
| NearRows 默认值 40→55 | Motion Control.c, config.c | 增加前瞻视野 |
| Cruise 默认值 5→13 | Motion Control.c, config.c | 匹配实际使用范围 |
| 添加 Steer Test 页面 | Motion Control.c/h, my_menu_demo.c | 强制偏差验证转向方向 |
| 修正 Steer Test Act 显示 | my_menu_demo.c | L<R→Act:L 等 |