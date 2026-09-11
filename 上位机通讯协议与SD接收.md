# 上位机通讯协议（HOST_COMPUTER_PROTOCOL）

> 本文件由 `HOST_COMPUTER_PROFILE_PROTOCOL.md` 与 `HOST_COMPUTER_SD_RECEIVER_TASK.md` 合并而来，
> 并同步了 MCU 端最近一次参数调整：**已删除内轮反转限幅 `inner_min_speed`**。
> MCU 端实现：`my_car/code/my_menu_demo.c`、`my_car/code/sd_record.c`、`my_car/code/Motion Control.c`。

---

# 第一部分：参数读取协议（SD 配置槽位）

用于**上位机读取小车 SD 卡中一键配置槽位（Stable / Fast / Max / Other）存储的参数**。
MCU 端实现 `sd_profile_send`。

## 1. 串口配置

| 项目 | 值 |
|---|---|
| 串口 | UART3 |
| 引脚 | B10 (TX) → 上位机 RX，B11 (RX) |
| 波特率 | 460800 |
| 数据位 / 校验 / 停止位 | 8N1 |

> 与 SD 回放（Playback）共用同一串口；发送完成后 MCU 自动调用 `debug_init()` 恢复调试串口。

## 2. 触发方式

OLED 菜单进入 **SD Card → 任意槽位（Stable/Fast/Max/Other）→ Send**，MCU 立即读取该槽位 SD 卡快照并发串口。

- 发送的是**槽位存储的快照**，不是当前运行值；只读操作；
- 无论成败 OLED 短暂显示 `Send SUCCESS / FAILED`。

## 3. 报文格式（文本，每行以 `\r\n` 结尾）

### 3.1 正常数据

```
===PROFILE:stable data===
straight_cruise=350
curve_cruise=350
short_cruise=350
brake_cruise=350
aim_row=32
steer_deadzone=0
auto_run_timeout=16
gyro_kd=7
track_threshold=150
dev_lpf_alpha=1.00
curve_row_threshold=50
short_row_threshold=55
straight_kp=63.00
straight_kd=70.00
straight_max_out=4000.00
short_kp=115.00
short_kd=110.00
short_max_out=5400.00
curve_kp=120.00
curve_kd=120.00
curve_max_out=5500.00
brake_kp=90.00
brake_kd=65.00
brake_max_out=5400.00
s_curve_cruise=350
s_curve_kp=60.00
s_curve_kd=100.00
s_curve_max_out=5400.00
long_straight_cruise=350
long_kp=60.00
long_kd=70.00
long_max_out=4000.00
launch_speed=4500
launch_seconds=0.15
left_speed_kp=1.00
left_speed_ki=0.05
left_speed_max_iout=4000.00
left_speed_max_out=8000.00
right_speed_kp=1.00
right_speed_ki=0.05
right_speed_max_iout=4000.00
right_speed_max_out=8000.00
no_s_start=12.50
no_s_end=13.60
force_curve_start=2.80
force_curve_end=4.50
force_curve_cruise=380
===END===
```

标签：Stable/Fast/Reverse/Other 对应 `stable data` / `fast data` / `reverse data` / `other data`。

### 3.2 无数据 / 校验失败

```
===PROFILE:stable data:NO DATA===
```

## 4. 字段类型对照表

| key | 类型 | 说明 |
|---|---|---|
| `straight_cruise` | int | 直道巡航速度 |
| `curve_cruise` | int | 弯道巡航速度 |
| `short_cruise` | int | 小减速巡航速度 |
| `brake_cruise` | int | 大减速巡航速度 |
| `aim_row` | int | 偏差计算行 |
| `steer_deadzone` | int | 转向死区 |
| `auto_run_timeout` | int | 自动巡线超时（秒） |
| `gyro_kd` | int | Z 轴角速度阻尼 |
| `track_threshold` | int | 出线检测灰度阈值 |
| `dev_lpf_alpha` | float | 偏差低通滤波系数 |
| `curve_row_threshold` | int | 弯道判定行阈值 |
| `short_row_threshold` | int | 减速区判定行阈值 |
| `straight_kp / straight_kd / straight_max_out` | float | 直道 PD 参数 |
| `short_kp / short_kd / short_max_out` | float | 小减速 PD 参数 |
| `curve_kp / curve_kd / curve_max_out` | float | 弯道 PD 参数 |
| `brake_kp / brake_kd / brake_max_out` | float | 大减速 PD 参数 |
| `s_curve_cruise` | int | S 弯巡航速度 |
| `s_curve_kp / s_curve_kd / s_curve_max_out` | float | S 弯 PD 参数 |
| `long_straight_cruise` | int | 长直道巡航速度 |
| `long_kp / long_kd / long_max_out` | float | 长直道 PD 参数 |
| `launch_speed` | int | 起步加速速度 |
| `launch_seconds` | float | 起步加速持续时间（秒） |
| `left_speed_kp / ki / max_iout / max_out` | float | 左轮速度 PI 参数 |
| `right_speed_kp / ki / max_iout / max_out` | float | 右轮速度 PI 参数 |
| `no_s_start / no_s_end` | float | S 弯可用窗口（秒），0,0 关闭 |
| `force_curve_start / force_curve_end` | float | 强制弯道区间（秒），0,0 关闭 |
| `force_curve_cruise` | int | 强制弯道专属巡航速度 |

> float 固定**两位小数**（如 `55.00`），解析可用 `atof`；int 用 `atoi`。
> 速度单位：5ms 编码器计数差（×4 脉冲），非轮速实际物理量。

## 5. 上位机解析流程（建议）

```
while (读取一行 line):
    if line 以 "===PROFILE:" 开头:
        if line 包含 ":NO DATA===": 标记无数据，清空缓存
        else: 提取 label，开始新槽位缓存
        continue
    if line == "===END===": 解析缓存全部 key=value，触发"收到完整参数"事件
    if line 包含 "=": key, value = split("=",1); 存入当前槽位缓存
```

要点：

1. 用缓冲区缓存整帧，收齐 `===END===` 再统一解析，避免半行；
2. 解析前先清空旧缓存，防止残留；
3. label 或字段数量可作为**协议版本校验**，不一致提示"协议不匹配"；
4. 如需更强完整性，可在 `===END===` 前加 `checksum=xxxx`，MCU 端同步实现。

## 6. 版本说明

| 版本 | 说明 |
|---|---|
| v2 | 删除 `inner_min_speed`；字段扩展至 46 个（速度 PI 左右分开、S 弯/长直道/大减速/启动/S 弯窗口/强制弯道） |

> 上位机若已实现 v1，需按 v2 更新字段表。v1（24 字段）含 `inner_min_speed`、`straight_alpha` 等已废弃项。

## 7. SD 卡存档格式与版本

`Send` 发送的是 SD 卡槽位中的**快照**，而不是运行值。SD 存档的二进制布局如下：

- 每个槽位写在 SD 卡单独一个扇区（512 字节），起始为 `SD_PROFILE_HEADER_SIZE = 12` 字节头，其后是 `SDProfilePayload` 结构体二进制序列化；
- 头内容：`MAGIC(0x4D435052u "MCPR") + 版本(uint16) + 校验`；载荷按小端序；
- 版本宏：`SD_PROFILE_VERSION`，与 MCU 上电检查一致，版本不匹配则视为无有效数据（`NO DATA`）。

| 版本 | 说明 |
|---|---|
| v9（当前） | 删除 `inner_min_speed` 内轮反转限幅字段；存档字段与第 4 节对照表一致 |
| v8 | 新增左右速度 PI 参数（左/右各 Kp/Ki/MaxIout/MaxOut） |
| ... | 旧版存档不再载入，需用 OLED 重新保存 |

> 配套：Flash 存储版本 `FLASH_PARAM_VERSION = 0x00100000`（v16），同步删除 `inner_min_speed`，旧 Flash 参数不再加载。
> 上位机只需关心第 4 节的文本字段；本节说明 SD 存档为何"变了"——旧版存档读不出是**版本号不匹配**导致的，属预期行为。

---

# 第二部分：SD 训练记录接收（Playback）

上位机 `D:\MRS\host_computer` 增加"SD 记录接收/回放"功能，接收单片机在 `Record Run` 模式保存的 SD 卡数据。

单片机执行 `SD Card -> Playback` 后通过串口发送：记录头 + 有效帧（每帧含二值图、边界、中线和运行数据）。
该功能不能影响现有 MyCar 图片数据集分析功能。

## 1. 单片机端当前状态

- `SD Card -> Record Run`：按 Auto Run 逻辑巡线并记录数据。
- `SD Card -> Playback`：停车后从 SD 卡读取本次记录，经 UART3 发送。
- UART：`UART3`；TX/RX：`B10 / B11`；波特率：`921600`
- 图像尺寸：`188 × 70`；记录帧率：约 `50 FPS`；最大时长：约 `40 秒`；最大帧数：`2000`
- 每扇区：`512 字节`；每帧：`5 个扇区 = 2560 字节`
- 发送顺序：`512 字节记录头 + 有效帧数 × 2560 字节`
- 多字节整数**小端序**；记录头和每帧均有 CRC32。

> 注意：第一部分参数读取波特率为 460800，本部分回放为 921600，均为同一 UART3。
> 若上位机对不上，请以实际 MCU 固件配置为准。

## 2. 串口数据协议

### 2.1 记录头（512 字节）

| 偏移 | 长度 | 类型 | 内容 |
|---:|---:|---|---|
| 0 | 4 | uint32 | Magic：`SRUN` |
| 4 | 2 | uint16 | 协议版本，当前为 `3` |
| 6 | 2 | uint16 | 扇区大小，当前为 `512` |
| 8 | 2 | uint16 | 图像宽度，当前为 `188` |
| 10 | 2 | uint16 | 图像高度，当前为 `70` |
| 12 | 2 | uint16 | 每帧扇区数，当前为 `5` |
| 14 | 2 | uint16 | 记录帧率，当前为 `50` |
| 16 | 4 | uint32 | 最大帧数，当前为 `2000` |
| 20 | 4 | uint32 | 本次有效帧数 |
| 24 | 4 | uint32 | 最终记录状态 |
| 28 | 2 | uint16 | 帧头长度，当前为 `40` |
| 30 | 2 | uint16 | 运行数据长度，当前为 `32` |
| 32 | 4 | uint32 | 二值图字节数，当前为 `1645` |
| 36 | 4 | uint32 | 三条线总字节数，当前为 `210` |
| 40 | 4 | uint32 | SD 数据起始扇区，当前为 `1` |
| 44 | 4 | uint32 | SD 记录区总扇区数，当前为 `10001` |
| 508 | 4 | uint32 | 前 508 字节 CRC32 |

记录状态：0 READY / 1 REC / 2 FULL / 3 STOP / 4 LINE_LOST / 5 TIMEOUT / 6 ERROR

> 协议版本 `5` 对应 MCU 端 `sd_record.c` 的 `RECORD_VERSION 0x0005`（v5：运行数据区新增左右速度环积分 I 项累加值，长度 57 字节）。

### 2.2 单帧结构（2560 字节）

帧头 0~39：

| 偏移 | 长度 | 类型 | 内容 |
|---:|---:|---|---|
| 0 | 4 | uint32 | Magic：`FRME` |
| 4 | 2 | uint16 | 协议版本 |
| 6 | 2 | uint16 | 帧头长度 |
| 8 | 4 | uint32 | 帧序号，从 0 开始 |
| 12 | 4 | uint32 | 时间戳（ms） |
| 16 | 2 | uint16 | 图像宽度 |
| 18 | 2 | uint16 | 图像高度 |
| 20 | 2 | uint16 | 图像字节数 |
| 22 | 2 | uint16 | 三条线总字节数 |
| 24 | 2 | uint16 | 运行数据字节数（当前为 57） |
| 28 | 4 | uint32 | 有效载荷长度 |
| 32 | 4 | uint32 | 图像数据偏移 |
| 36 | 4 | uint32 | 运行数据偏移 |

二值图 40~1684：`188 × 70 = 13160 bit = 1645 byte`，按行打包，字节内低位到高位，`1=白道`。

左右边界和中线 1685~1894：各 70 字节/行一个横坐标（左边界、右边界、中线）。

运行数据 1895~1951（共 57 字节）：

| 相对偏移 | 长度 | 类型 | 内容 |
|---:|---:|---|---|
| 0 | 2 | int16 | 偏差 deviation |
| 2 | 2 | int16 | 左电机输出 |
| 4 | 2 | int16 | 右电机输出 |
| 6 | 1 | uint8 | 道路类型 road_type |
| 7 | 1 | uint8 | Otsu 阈值 |
| 8 | 1 | uint8 | line_valid |
| 9 | 1 | uint8 | cross_active |
| 10 | 1 | uint8 | near_avg |
| 11 | 1 | uint8 | 当前目标行 aim_row |
| 12 | 4 | float32 | PD 输出 |
| 16 | 4 | float32 | 陀螺仪补偿输出 |
| 20 | 4 | float32 | 中线拟合斜率 / lock_row |
| 24 | 4 | float32 | gyro_z |
| 28 | 4 | uint32 | 帧序号副本 |
| 32 | 1 | uint8 | 斜入状态 diag_state |
| 33 | 2 | int16 | 左编码器速度 encoder_left_speed |
| 35 | 2 | int16 | 右编码器速度 encoder_right_speed |
| 37 | 2 | int16 | 左目标速度 target_speed_left |
| 39 | 2 | int16 | 右目标速度 target_speed_right |
| 41 | 4 | float32 | 左速度环 PI 总输出 speed_pi_left |
| 45 | 4 | float32 | 右速度环 PI 总输出 speed_pi_right |
| 49 | 4 | float32 | 左速度环积分 I 项累加值 speed_i_left |
| 53 | 4 | float32 | 右速度环积分 I 项累加值 speed_i_right |

CRC32：偏移 2556，长度 4，校验范围为前 2556 字节。

## 3. 上位机待开发功能

### 3.1 串口接收
可选串口，默认 921600；提供开始/停止按钮；用缓存和完整包长判断，不能假设一次读全；先收 512 字节解析记录头，再按有效帧数收每帧；支持中途停止。

### 3.2 协议校验
检查记录头与每帧的 Magic/版本/尺寸/CRC32；出错时显示具体位置，不能把错误字节错当下一帧；尺寸优先读记录头，不写死 `188 × 70`。

### 3.3 进度显示
已收帧数 / 总帧数 / 百分比 / 字节速度 / CRC 正确帧数与错误帧数 / 最终记录状态 / 接收中、完成、停止、失败状态。

### 3.4 数据保存
每次接收建独立目录 `sd_records/20260731_153000/`：

- `record.bin`：完整原始数据，便于重解析；
- `metadata.json`：记录头、接收时间、协议版本、图像尺寸、最终状态；
- `runtime.csv`：每帧一行运行数据；
- `frames/`：还原的黑白图 `000000.bmp`...，供数据集功能加载；
- 不覆盖 Stable/Fast 参数；只收 Playback 串口数据，不改 SD 卡。

### 3.5 回放与可视化
支持上一帧/下一帧/播放/暂停/帧号跳转；显示原始二值图；可勾选显示左边界、右边界、中线、目标行、十字状态、道路类型；同步显示偏差、电机输出、PD 输出、陀螺仪补偿、斜率、时间戳；提供"旋转 180° 显示"选项（仅显示）。

## 4. 与现有上位机的关系

- 目标目录：`D:\MRS\host_computer`；
- `algorithms/mycar_algorithm.py` 不应被接收模块擅自修改；
- 新功能作为独立模块/页面接入，`frames` 目录应能被数据集浏览打开；
- 接收线程不能阻塞 UI 主线程；
- 本任务暂不改 MCU 协议；发现问题先记录再与 MCU 端确认。

## 5. 验收标准

1. 单片机记录一次不少于 100 帧；
2. 上位机能完整接收记录头及全部有效帧；
3. 所有帧 CRC32 通过；
4. 接收帧数与 MCU OLED 的 `Frames` 一致；
5. 首帧和末帧正确还原为 `188 × 70` 黑白图；
6. 左右边界、中线、控制数据与图像同步显示；
7. 中途停止不卡死；
8. 再次接收较短记录不混入上次数据；
9. 不影响现有 MyCar 算法和数据集功能。

## 6. 实施顺序

1. 阅读 `D:\MRS\host_computer` 当前 UI、线程、数据集结构；
2. 先做独立协议解析器及 CRC32 单元测试；
3. 用保存的模拟二进制数据验证解析；
4. 完成串口接收线程与进度状态；
5. 完成文件保存；
6. 接入现有 UI 和逐帧可视化。

开始制作前，再次核对 `my_car/code/sd_record.c` 当前协议，防止 MCU 代码在本任务文档创建后继续变化。