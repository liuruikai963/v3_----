# 项目对话上下文 —— 智能车巡线系统

> 最后一次更新：2026-08-08
> **提示**：每次重大修改后请在本文件末尾追加记录（日期 + 改了什么 + 原因），便于后续追溯。

> **【自动记录规则】** 每次对算法、控制逻辑、参数体系、硬件配置进行重大修改后，
> **必须**在 [`CHANGES.md`](CHANGES.md) 顶部追加一条记录，
> 格式：`### YYYY-MM-DD | 简述` + 改动详情表格。时间精确到小时。

---

## 0. 当前待办

- 上位机与 MCU 十字补线参数已对齐（下拐点稳定阈值 <3、补线停止 10 行）。
- 3×3 均值滤波已从 MCU/上位机两端移除（帧率考虑），`AverageFilter3x3` 保留停用注释。
- 死代码已清理：`motor_get_pwm_duty`、`LeastSquaresFit`、test 页整链（含 `add_title`）。
- **摄像头诊断页面**：新增 CAM Diag 菜单项，进入时分步检测 SCCB→UART→DVP，显示硬件排查建议。
- **陀螺仪使用位置**：`mc_imu_read()` 采样 → `g_gyro_z` → `g_gyro_output = -gyro_kd * g_gyro_z` → 叠加到转向 PD 输出（[Motion Control.c:318-337](file:///d:/MRS/project/summer/裸片/v3/code/Motion%20Control.c#L318-L337)）。Data 页 GyroZ 不更新可能原因：`imu_init_ok=0`（IMU 初始化失败）或模式不是 MONITOR/AUTO_RUN。
- **十字拐点远近区分**：靠 row 值排序（近小远大），上/下靠突变方向区分（远侧张开、近侧收拢），搜索方向强化区分（上拐点近→远扫，下拐点从远→近反扫）。
- **摄像头 FPS 修改影响**：改 `MT9V03X_FPS_DEF` 到 60 时，`SD_RECORD_FPS` 也需同步改 60，否则录制时长缩水、上位机回放速度偏慢 20%。
- **OLED 画面水平偏移**：软件无可调参数（`MT9V03X_LR_OFFSET` 在 188 宽度下无效），需物理调整摄像头位置。
- 下次实车验证重点：新参数（straight=3400、short=500、curve=2900、aim_row=33）下的入弯/环岛表现。

## 1. 硬件引脚布局

> **双板引脚统一由 `v3/code/board_config.h` 管理**（`BOARD_VER_A`=胡子晨板子 / `BOARD_VER_B`=裸片专用），
> 下表为各外设的"当前激活套"（第一套 A）。切换配置改 board_config.h 顶部开关宏后重新编译。

| 功能 | 外设/接口 | 第一套（A） | 第二套（B） |
|---|---|---|---|
| **Debug** | UART3 | B10(TX)/B11(RX) 115200 | 同左 |
| 摄像头 (MT9V03X) | DVP | A9,A10,C8,C9,C11,B6,B8,B9; A6(PCLK),A5(VSYNC),A4(HSYNC) | 同左 |
| 摄像头配置口 | UART5/SCCB | D2(TX/SCL), C12(RX/SDA) 9600 | 同左 |
| OLED | 软SPI | D14(SCK)/D13(MOSI)/D12(RES)/D10(CS)/D11(DC) | B1/B0/C5/A7/C4 |
| SD卡 | 硬件SPI | SPI_1: B3(SCK)/B5(MOSI)/B4(MISO), CS=C10 | SPI_2: B13/B15/B14, CS=B12 |
| IMU660RA | 硬件SPI | SPI_2: B13(SCK)/B15(MOSI)/B14(MISO), CS=D8 | SPI_3: B3/B5/B4, CS=C10 |
| KEY | GPIO | K1~K6 = E1/E4/E3/E6/E5/E2 | E3/E5/E6/E4/E2/C13 |
| ToF模块 | EXTI | A13（中断预留，未启用） | 同左 |

### 电机引脚（开环 PWM，无编码器）
- 左电机正转：D3 / 反转：D1
- 右电机正转：D5 / 反转：D7
- 同一电机两路 PWM 严禁同时输出（motor_set_speed 内互锁）

---

## 2. 核心文件位置

| 路径 | 说明 |
|---|---|
| `v3/code/Motion Control.c/h` | 主控流程：图像流水线 + 直弯判断 + 差速控制 |
| `v3/code/General_algorithm.c/h` | 通用算法：Otsu、最长白列搜线、位置式 PD |
| `v3/code/Scene_optimization_algorithm.c/h` | 十字拐点检测 + 补线 + 非十字归线 |
| `v3/code/config.c/h` | 全局运行参数（Flash 持久化） |
| `v3/code/board_config.h` | **双板引脚配置**（OLED/SD/IMU/KEY，BOARD_VER_A/B 宏切换） |
| `v3/code/flash.c` | Flash 参数存取（v7，buf[27]） |
| `v3/code/my_menu_demo.c/h` | OLED 菜单 + SD 槽位存取 + 参数发送 |
| `v3/code/sd_record.c/h` | SD 训练记录 + Playback 串口发送 |
| `v3/code/my_sd_card.c/h` | SD SPI 驱动（统一 sd_read_sector/sd_write_sector） |
| `v3/code/menu.c/h` | 菜单库（结构体 + 渲染 + 按键） |
| `v3/code/motor.c/h` | 电机驱动（开环 PWM） |
| `D:\MRS\host_computer\` | **真正在用的上位机** |

---

## 3. 算法说明（当前版本）

### 图像处理流水线（Motion Control.c `mc_image_process`）
1. **原图复制** → 逐像素复制到 `g_processed_image`（**不滤波**，2026-08-08 移除）
2. **全局 Otsu** → 整幅 70 行求二值化阈值
3. **最长白列搜线**（`LongestWhiteColumnSearch`）→ 每列从 row0 数连续白点 → 左右最长白列 → 逐行白→黑跳变找边界；**函数内部已按小车视角镜像输出**
4. **十字补线**（`FindCrossTurnPoint` + `CrossLineRepair`）→ 四拐点/混合补线；非十字帧执行 `BoundaryReturnLineRepair` 归线
5. **出线判定** → 近 3 行平均灰度 < `g_track_threshold` → 停车锁定，需退出重进
6. **直弯判断**（`mc_update_road_by_auxiliary_lines`）→ 左右边界各拟合斜率并钳位（左[-1.2,-0.35]、右[0.35,1.2]）→ 求交点行号 → 锁定更近一侧 → 阈值分类
7. **单行偏差** → `dev = 94 - center_line[aim_row-1]`
8. **DevAlpha 低通**（1.0=不过滤）
9. **死区** → |dev| < deadzone 置 0
10. **对应道路 PD**（straight/short/curve 独立 PD）

### 控制节拍（TIM2，5ms，`MotionControl_ControlTick`）
- 只执行：IMU 读取 → `gyro_kd` 角速度阻尼 → 差速计算 →（AUTO_RUN 模式下）输出电机
- 差速公式：`left = base + (PD + gyro_output)`、`right = base - (PD + gyro_output)`
- 等比限幅到 `MC_MOTOR_LIMIT(8000)`；内侧轮按 `g_inner_min_speed` 钳位（负=允许反转幅度，正=最低正转）

### 直弯判断（交点行号锁定法）
- 交点行号 > `short_row_threshold(57)` → 直道
- 交点行号 ≤ `curve_row_threshold(52)` → 弯道
- 之间 → 短直道
- 道路切换瞬间清空 PD 历史，避免 D 项突变

### 摄像头方向（旋转 180° 后）
- **row 0 = 离车最近**（车头前方），row 69 = 最远处
- 左右镜像：**小车左边界 = 图像数组大列号侧（col 187 附近）**，**小车右边界 = 数组小列号侧（col 0 附近）**
- 搜线内部已按小车视角镜像，调用方拿到 left/right 无需再交换

### 十字补线参数（2026-08-08 与上位机对齐）
- 反向找下拐点连续两行稳定阈值：`<3`（原 <5）
- `SC_UPPER_STOP_VALID_ROWS = 10`（仅有上拐点时向近处补线的停止行数）
- 其余：四拐点触发需最长丢线≥4 + 四拐点齐全 + 左右上下拐点行差≤30；上拐点远端 8 点拟合

---

## 4. OLED 菜单结构

```
首页:
├─ Speed Tune   → AimRow / DeadZone / TrackTH / RunTime / DevAlpha / [Save Flash]
├─ Drive Tune   → Straight / Short / Curve（子页） / CurveRow / ShortRow / GyroKd / InnerMin / [Save Flash]
│                 ├─ Straight:  Cruise / Kp / Kd / Alpha / MaxOut
│                 ├─ Short:     Cruise / Kp / Kd / Alpha / MaxOut
│                 └─ Curve:     Cruise / Kp / Kd / Alpha / MaxOut
├─ Data         → Deviation / GyroZ / PD_Output / GyroOut / LockRow / Road / Left/Right Motor（动态刷新）
├─ Motor Test   → 按键测单电机正反转（速度 5000 = 50% 占空比）
├─ Track Test   → 出线检测显示（OutTrack/Avg）
├─ Auto Run     → 发车前摄像头预览 → Run On/Off
├─ CAM Diag     → 摄像头初始化诊断（SCCB→UART→DVP 分步检测 + 排查建议）
└─ SD Card      → Stable / Fast / Max / Other（各含 Load/Save/Send）/ Record Run / Playback
```

OLED 显示特性：垂直+水平镜像（`oled_show_gray_image_flip`），row 0 显示在屏幕底部。

---

## 5. 可调参数（config.c 默认值）

| 参数 | 默认值 | 说明 |
|---|---|---|
| straight_cruise | 3400 | 直道巡航速度（范围 -3000~8000，负=基础反转） |
| short_cruise | 500 | 直弯过渡速度（0=不主动加速；负=反转减速过渡） |
| curve_cruise | 2900 | 弯道巡航速度（负=基础反转） |
| aim_row | 33 | 偏差计算行 |
| steer_deadzone | 2 | 转向死区 |
| auto_run_timeout | 14 | 巡线超时（秒） |
| gyro_kd | 7 | Z 轴角速度阻尼 |
| inner_min_speed | -4000 | 内侧轮下限（负=反转幅度，正=最低正转），范围 -5000~7000 |
| track_threshold | 150 | 出线检测灰度阈值 |
| dev_lpf_alpha | 1.00 | 偏差低通系数 |
| curve_row_threshold | 52 | 交点行号≤此值→弯道 |
| short_row_threshold | 57 | 交点行号≤此值→短直道 |
| straight PD | 55 / 60 / 1.0 / 4000 | Kp/Kd/Alpha/MaxOut |
| short PD | 95 / 130 / 1.0 / 5400 | 同上 |
| curve PD | 95 / 140.5 / 1.0 / 5400 | 同上（Kp=95，与 short 相同） |

### Flash 存储（flash.c）
- 位置：扇区 63 页 3，`buf[27]`（24 参数 + version + checksum + magic）
- 版本：`FLASH_PARAM_VERSION = 0x00070000`（v7，含 inner_min_speed）
- 版本不匹配或校验失败 → 使用 config.c 默认值

### SD 卡槽位（my_menu_demo.c）
- 卡尾倒数第 2~5 扇区：Stable(count-2) / Fast(count-3) / Other(count-4) / Max(count-5)
- `SD_PROFILE_VERSION = 0x0002`（v2，含 inner_min_speed；旧存档版本不匹配需重新 Save）
- 卡上最后一个扇区（count-1）已无用途（原 test/demo 已删除）

### SD 训练记录（sd_record.c）
- 0 号扇区记录头 + 1~10000 扇区帧数据（每帧 5 扇区 = 2560B）
- 每帧含：帧头 + 1bit 二值图 + 左右边界/中线 + 运行数据 + CRC32

---

## 6. 串口协议

| 用途 | 波特率 | 说明 |
|---|---|---|
| 参数 Send | 460800 | `===PROFILE:<label>===` + `key=value` 文本，见 HOST_COMPUTER_PROFILE_PROTOCOL.md |
| SD Playback | 921600 | 512B 记录头 + 每帧 "SDFR"+帧号+2560B×2 份（单向） |
| Debug | 115200 | 库默认，`debug_init()` |

---

## 7. 上位机（D:\MRS\host_computer）

- 入口 `main.py`，核心算法 `algorithms/mycar_algorithm.py`
- 与 MCU 完全对齐：无空间滤波、最长白列搜线、十字补线阈值（<3 / 10 行）、交点行号直弯判断
- 功能：图像预览、十字拐点/补线显示、SD 记录回放（`sd_record_window.py`）、参数接收（`profile_window.py`）
- 分析脚本：`tools/analysis/analyze_cross.py`、`analyze_frame167.py`

---

## 8. 本会话改动记录（2026-08-08）

| 改动 | 文件 | 详情 |
|---|---|---|
| 十字参数对齐 | `Scene_optimization_algorithm.c` | 下拐点稳定阈值 5→3、SC_UPPER_STOP_VALID_ROWS 5→10 |
| 删除滤波 | `mycar_algorithm.py` + 分析脚本 | 上位机 `_mean_filter` 移除；MCU 端标注停用 |
| 死代码清理 | motor/General_algorithm/menu/my_menu_demo | motor_get_pwm_duty、LeastSquaresFit、test 页整链、add_title |
| 默认参数 | config.c | straight=3600、short=0、curve=2700、aim_row=35、curve_th=52、short/curve Kp=90/Kd=130 |
| 文档清理 | — | 删除过时 README.md、交接总结.md；CHANGES.md 补记；CONTEXT.md 重写 |
