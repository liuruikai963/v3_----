# 项目对话上下文 —— 智能车巡线系统

> 最后一次更新：2026-07-31
> **提示**：每次重大修改后请在本文件末尾追加记录（日期 + 改了什么 + 原因），便于后续追溯。

> **【自动记录规则】** 每次对算法、控制逻辑、参数体系、硬件配置进行重大修改后，
> **必须**在 [`CHANGES.md`](file:///d:/MRS/project/summer/v3_修改引脚/CHANGES.md) 顶部追加一条记录，
> 格式：`### YYYY-MM-DD HH:MM | 简述` + 改动详情表格。时间精确到小时。
> CHANGES.md 按时间倒序排列（新 → 旧，顶部最新）。

---

## 0. 当前待办

- 已完成 MCU 的 `Record Run` 和 `Playback` 功能。
- 后续需要在 `D:\MRS\host_computer` 增加 SD 训练记录串口接收、校验、保存和回放功能。
- 详细协议及验收要求见 [`HOST_COMPUTER_SD_RECEIVER_TASK.md`](HOST_COMPUTER_SD_RECEIVER_TASK.md)。
- 当前只建立任务文档，**尚未修改上位机**。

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

### 电机引脚
- 左电机正转：D1 / TIM10_PWM_MAP3_CH1
- 左电机反转：D3 / TIM10_PWM_MAP3_CH2
- 右电机正转：D7 / TIM10_PWM_MAP3_CH4
- 右电机反转：D5 / TIM10_PWM_MAP3_CH3

### UART 分配原则
- UART3 被 Debug 占用
- ANO 协议（ano.c）若启用需避开 UART3，换到其他 UART（如 UART8 C4/C5）
- 下载功能使用 UART8 C4/C5，通过 WCH-LINK USB 连 PC

---

## 2. 核心文件位置

| 路径 | 说明 |
|---|---|
| `v3/code/Motion Control.c` | MCU 主算法（精简版，约 580 行） |
| `v3/code/config.c/h` | 全局参数变量 |
| `v3/code/flash.c` | Flash 参数持久化 |
| `v3/code/my_menu_demo.c` | OLED 菜单 + Data 页面 |
| `libraries/zf_device/zf_device_oled.c/h` | OLED 驱动（含自定义翻转函数） |
| `D:\MRS\host_computer\` | **真正在用的上位机**（项目内副本已删除） |
| `codex_backups/20260720_before_realtime_safety/` | 旧版备份 |

---

## 3. 算法说明（当前版本）

### Motion Control.c 处理流程

1. **3×3 均值滤波** → 只处理 row 0~69（共 70 行）
2. **全局 Otsu** → 基于这 70 行求阈值（更贴近近处赛道亮度）
3. **最长白列搜线法** → 每列从 row 0 向下数连续白点 → 找左右最长白列 → 逐行白→黑跳变找边界
4. **中线 = (左+右)/2**，丢失行继承上一行
5. **出线检测** → 扫 row 0~(OutTrack-1) 任意位置有白点即有赛道，全黑才停车
6. **单行取偏差** → 取顶部第 TargetRow 行中线，dev = 94 - center_line
7. **一阶低通滤波** → `dev = 0.5*dev_old + 0.5*dev_raw`
8. **转向控制** → 死区 → 曲率增益放大 → P×dev - D×gyro_z
9. **差速输出** → left = base + steer, right = base - steer，等比限幅 ±35

### 摄像头方向（旋转 180° 后）
- **row 0 = 离车最近**（车头前方）
- **row 69 = 算法处理的最远处**
- 左右也镜像翻转

### 左右坐标约定（重要，勿忘）
> **本项目内所有"左/右"，默认指小车的实际左/右**（从车尾往车头看）。
> - **小车左边界 = 图像数组右边（大列号侧，col 187 附近）找出的边界**
> - **小车右边界 = 图像数组左边（小列号侧，col 0 附近）找出的边界**
>
> 摄像头物理旋转 180° 后，数组左右与小车实际左右相反：
> - 数组大列号侧（col 187 附近） = 小车左侧
> - 数组小列号侧（col 0 附近） = 小车右侧
>
> 搜线函数 `LongestWhiteColumnSearch`（[General_algorithm.c](file:///d:/MRS/project/summer/v3_修改引脚/v3/code/General_algorithm.c)）**内部已按小车视角镜像处理**：
> - `left_edge` = 小车左边界（数组大列号侧），找不到兜底 width-1(187)
> - `right_edge` = 小车右边界（数组小列号侧），找不到兜底 0
> - 有效判定 `left > right`（小车视角：左=大列号、右=小列号）
>
> **调用方拿到的 left/right 就是小车实际左右，不需要再交换**（`mc_image_process` 中已删除原交换代码）。
> 中线 `(左+右)/2` 对称，不受镜像影响。
>
> 依赖此约定：十字拐点 `Find*Corner`、补线 `run()`、归线 `BoundaryReturnLineRepair`（默认值 187/0）、`repair_cross_center` 宽度取绝对值。
> 上位机 `mycar_algorithm.py` 的 `_scan_edges()` 同样在内部按小车视角镜像输出（已删除 `mcu_left = array_right` 交换），两边一致。

### 算力优化
- 摄像头硬件裁剪为 70 行（`MT9V03X_H = 70`，原 120 行），节省 ~19KB RAM
- `MC_IMAGE_H` 直接等于 `MT9V03X_H = 70`，算法和缓冲区大小统一
- 已删除旧的 `MC_PROC_H` 宏（不再需要两套宏）

### 道路类型判定（直道/短直道/弯道）
- **三道路类型**：直道、短直道、弯道，各有独立 Cruise + PD（config.c）
- **分类依据**：最小二乘拟合中线斜率 `|slope|`（补线后中线，十字帧同样拟合）
  - `|slope| < g_short_threshold` → 直道
  - `g_short_threshold ≤ |slope| < g_curve_threshold` → 短直道
  - `|slope| ≥ g_curve_threshold` → 弯道
- **每帧立即切换**：十字补线成功不再强制直道，道路类型统一由斜率决定（类型切换瞬间清 PD 历史）
- **拟合点数不足**（<5）时保留当前道路类型不变
- **斜率拟合范围**：row0 ~ min(左右最长白列)行，十字帧用补线后的中线、非十字帧用归线前真实中线

---

## 4. OLED 菜单结构

```
首页:
├─ Speed Tune   → Cruise / KSteer / TargetRow / OutTrack / DeadZone / [Save Flash]
├─ Data         → deviation / gyroZ ctrl / Left Motor / Right Motor（动态刷新）
├─ Camera       → 实时预览（70行，垂直翻转：row 0 在屏幕底部）
├─ Photo Record → Enter 切换录/停，Leave 退出
├─ Download     → 显示帧数 → Enter 开始发送 → 进度条 → 完成
├─ Motor Test   → 按键控制左右电机正反转（独立于巡线）
└─ Steer Test   → 强制偏差 +/−，验证转向方向
```

### OLED 显示特性
- **垂直翻转**：调用 `oled_show_gray_image_flip()`，row 0 显示在屏幕底部，匹配人眼视觉
- 该函数定义在 `libraries/zf_device/zf_device_oled.c`（公开 API）
- 菜单库 `add_value()` 等仅支持 ASCII，不支持中文标签

---

## 5. 可调参数（OLED 菜单 / Flash 持久化）

| 参数 | 变量 | 默认值 | 范围 | 说明 |
|---|---|---|---|---|
| 巡航速度 | g_mc_cruise_speed | 13 | 0~100 | 基础占空比（最终限幅 ±35） |
| 转向 P | g_mc_k_steer | 0.25 | 0.01~2.0 | 偏差→转向力放大倍数 |
| 目标行 | g_mc_near_rows | 35 | 1~70 | 取顶部第几行算偏差 |
| 出线检测行数 | g_mc_out_track_rows | 3 | 1~70 | 底部几行全黑判出线 |
| 转向死区 | g_mc_steer_deadzone | 3 | 0~20 | 偏差小于此像素不转向 |

### Flash 存储
- 缓冲区 `buf[7]`：[0]=cruise, [1]=k_steer, [2]=out_track, [3]=near_rows, [4]=version, [5]=checksum, [6]=magic
- 旧的 `g_mc_curve_slow` 已删除（曲率模式不再降速，改为放大转向）

---

## 6. 转向控制公式

```c
// 曲率检测：row30 vs row60 的中线差
curve_degree = |center_line[30] - center_line[60]|

// 曲率增益
if (curve_degree > 30)      curve_gain = 2.0   // 急弯
else if (curve_degree > 15) curve_gain = 1.5   // 中弯
else                        curve_gain = 1.0   // 直道

// 死区
if (|dev| < g_steer_deadzone) dev = 0

// 转向力
steer = curve_gain * g_k_steer * dev - MC_K_DAMP * gyro_z
     = curve_gain * 0.25 * dev - 0.04 * gyro_z

// 限幅 ±70
steer = clamp(steer, -70, 70)

// 差速输出
left  = base + steer
right = base - steer

// 等比限幅到 ±35
if (peak > 35) { left *= 35/peak; right *= 35/peak; }
left  = clamp(left,  -35, 35)
right = clamp(right, -35, 35)
```

### 转向方向（摄像头旋转 180° 后）
- 偏差 > 0（车偏左）→ steer > 0 → left 加速 / right 减速 → **右转修正**
- 偏差 < 0（车偏右）→ steer < 0 → left 减速 / right 加速 → **左转修正**

---

## 7. 出线检测逻辑（2026-07-25 新版）

```
扫 row 0 ~ row (OutTrack-1)（默认 0~2）的全部 188 列像素：
  - 任意位置有白点（灰度 > Otsu阈值）→ g_line_valid = 1 → 正常巡线
  - 全部黑色 → g_line_valid = 0 → base_speed = 0 停车
```

**优点**：
- 不要求白点在同一列连续，分散白点也能识别
- 十字路口（全白）不会误判
- row 0 是黑但 row 1 是白时仍能正确识别

---

## 8. 图像录制与下载流程

### 录制
1. MCU OLED 菜单 → **Photo Record** → 按 Enter 开始 → 跑一圈 → 按 Enter 停止
2. 降帧率：每 10 帧存 1 帧（约 5fps）
3. SD 卡存储从扇区 1024 开始

### 下载
1. WCH-LINK USB 线连电脑
2. MCU OLED → **Download** → 按 Enter 发送
3. PC 双击 `D:\MRS\host_computer\download.bat`
4. 文件保存到 `D:\MRS\host_computer\sd_frames\{时间}_{命名}\`

---

## 9. 本会话改动记录

### 2026-07-25 改动

| 改动 | 文件 | 详情 |
|---|---|---|
| 摄像头旋转 180° 适配 | Motion Control.c | col_white_count 扫描方向反转，有效行范围改 count，搜线条件改 row<valid_end，偏差取行改 near_rows-1，差速符号翻回 |
| 出线逻辑重写 | Motion Control.c | 从"同列连续白点≥5"改为"扫 row 0~N-1 任意位置有白点"，避免分散白点误判 |
| 曲率转向增益 | Motion Control.c | 新增 row30 vs row60 中线差检测，急弯×2.0、中弯×1.5、直道×1.0；删除旧的 base_speed 降速逻辑 |
| 转向死区 | Motion Control.c, config, my_menu_demo | 新增 g_mc_steer_deadzone，OLED 可调 |
| 陀螺仪低通滤波 | Motion Control.c | g_gyro_z 加一阶低通（α=0.3），抑制 D 项噪声 |
| 算力优化 | Motion Control.c, Motion Control.h | 新增 MC_PROC_H=70，滤波/Otsu/搜线只处理 70 行，节省约 42% |
| OLED 垂直翻转显示 | zf_device_oled.c/h, my_menu_demo.c | 新增 oled_show_gray_image_flip()，row 0 显示在屏幕底部 |
| 参数清理 | config, flash, Motion Control, my_menu_demo | 删除 g_mc_curve_slow，Flash buf[2] 改存 out_track_rows |
| 参数改名 | my_menu_demo.c | NearRows → TargetRow（OLED 不支持中文） |
| 删除上位机副本 | host_computer_app/ | 项目内副本已删，真正上位机在 D:\MRS\host_computer |

### 2026-07-24 改动（历史）

| 改动 | 详情 |
|---|---|
| 添加 g_mc_near_rows 可调参数 | OLED 菜单 + Flash 持久化 |
| 转向方向修正 | left = base + steer, right = base - steer |
| 弯道减速平滑化 | base -= abs(dev)×Slow/100 |
| K_DAMP 减半 | 0.08 → 0.04 |
| MCU 上限限幅 ±35 | base/left/right 全部 clamp 到 ±35 |
| 偏差滤波加快 | 0.7/0.3 → 0.5/0.5 |
| 添加 Steer Test 页面 | 强制偏差验证转向方向 |

---

## 10. Git 提交历史（近期）

```
c3aef1e  上一个+只看70+oled显示反转
62bb4a4  上一个+转弯分段+死区
ffe8e43  修改为底部全黑为出线
f78a260  修改冲出赛道为底部全黑色
aa0d3e6  引脚正确有方向测试，但是转弯和出线有问题
```
