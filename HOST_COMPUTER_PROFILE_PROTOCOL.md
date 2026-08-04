# 上位机参数读取协议（HOST_COMPUTER_PROFILE_PROTOCOL）

本协议用于**上位机读取小车 SD 卡中一键配置槽位（Stable / Fast / Max / Other）存储的参数**。
MCU 端实现在 `v3/code/my_menu_demo.c`（`sd_profile_send`）。

---

## 1. 串口配置

| 项目 | 值 |
|---|---|
| 串口 | UART3，引脚 **B10 (TX)** → 上位机 RX |
| 波特率 | **460800** |
| 数据位 / 校验 / 停止位 | **8N1**（8 数据位、无校验、1 停止位） |

> 与 SD 回放（Playback）使用同一串口和波特率。发送完成后 MCU 自动调用 `debug_init()` 恢复调试串口，不影响其他功能。

## 2. 触发方式

在 OLED 菜单进入 **SD Card → 任意槽位（Stable/Fast/Max/Other）→ Send**，按下后 MCU 立即读取该槽位存在 SD 卡上的参数快照并通过串口发送。

- 发送的是**槽位中存储的快照数据**，不是小车当前运行值；
- 该操作只读，不修改任何运行参数；
- 无论成功失败，OLED 都会短暂显示 `Send SUCCESS / FAILED`。

## 3. 报文格式（文本，每行以 `\r\n` 结尾）

### 3.1 正常数据

```
===PROFILE:stable data===
straight_cruise=3600
curve_cruise=2600
short_cruise=2700
aim_row=43
steer_deadzone=2
auto_run_timeout=15
gyro_kd=6
inner_min_speed=-1000
track_threshold=160
dev_lpf_alpha=1.00
short_threshold=0.19
curve_threshold=0.80
straight_kp=55.00
straight_kd=50.00
straight_alpha=0.95
straight_max_out=5000.00
short_kp=65.00
short_kd=50.00
short_alpha=0.95
short_max_out=5000.00
curve_kp=71.00
curve_kd=50.00
curve_alpha=0.95
curve_max_out=5000.00
===END===
```

标签说明：Stable / Fast / Max / Other 四个槽位对应的 label 分别为
`stable data` / `fast data` / `max data` / `other data`。

### 3.2 无数据 / 校验失败

槽位从未保存、版本不匹配或 CRC 校验失败时，只发送一行：

```
===PROFILE:stable data:NO DATA===
```

## 4. 字段类型对照表

| key | 类型 | 说明 |
|---|---|---|
| `straight_cruise` | int | 直道巡航速度 |
| `curve_cruise` | int | 弯道巡航速度 |
| `short_cruise` | int | 短直道巡航速度 |
| `aim_row` | int | 偏差计算行 |
| `steer_deadzone` | int | 转向死区 |
| `auto_run_timeout` | int | 自动巡线超时（秒） |
| `gyro_kd` | int | Z 轴角速度阻尼 |
| `inner_min_speed` | int | 内侧轮速度下限（负=允许反转，正=最低正转） |
| `track_threshold` | int | 出线检测灰度阈值 |
| `dev_lpf_alpha` | float | 偏差低通滤波系数 |
| `short_threshold` | float | 短直道判定阈值 |
| `curve_threshold` | float | 弯道判定阈值 |
| `straight_kp / straight_kd` | float | 直道 PD 参数 |
| `straight_alpha` | float | 直道 D 项滤波 |
| `straight_max_out` | float | 直道 PD 输出上限 |
| `short_kp / short_kd` | float | 短直道 PD 参数 |
| `short_alpha` | float | 短直道 D 项滤波 |
| `short_max_out` | float | 短直道 PD 输出上限 |
| `curve_kp / curve_kd` | float | 弯道 PD 参数 |
| `curve_alpha` | float | 弯道 D 项滤波 |
| `curve_max_out` | float | 弯道 PD 输出上限 |

> 所有 float 固定输出 **两位小数**（如 `55.00`），解析可用 `atof`；int 用 `atoi`。

## 5. 上位机解析流程（建议）

```
while (读取一行 line):
    if line 以 "===PROFILE:" 开头:
        if line 包含 ":NO DATA===":
            标记该槽位无数据，清空当前缓存
        else:
            提取 label，开始新的槽位缓存
        continue
    if line == "===END===":
        解析当前槽位缓存中的全部 key=value，触发"收到完整参数"事件
        continue
    if line 包含 "=":
        key, value = line.split("=", 1)
        存入当前槽位缓存（按第 4 节对照表映射到你的参数对象）
```

实现要点：

1. **用缓冲区缓存一帧完整报文**，收到 `===END===` 后再统一解析赋值，避免半行处理；
2. 解析前先清空旧的 key-value 缓存，防止上一帧残留；
3. label 可作为**协议版本标识**：若后续新增/删除字段，可在上位机里对比 label 或字段数量，不一致时提示"协议不匹配"；
4. 如需更强的完整性保证，可在此基础上增加整体校验（例如在 `===END===` 前增加一行 `checksum=xxxx`，MCU 端可同步实现）。

## 6. 版本说明

| 版本 | 说明 |
|---|---|
| v1（当前） | 24 个字段，文本协议，`\r\n` 行分隔，无整体校验 |

> 若上位机已实现 v1 解析，MCU 端新增字段时请同步递增本节版本并更新本文件。
