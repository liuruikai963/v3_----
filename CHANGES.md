# 变更日志 (CHANGES.md)

> **更新规则**（自动触发）：
> 每次对算法、控制逻辑、参数体系、硬件配置进行重大修改后，**必须**在本文件顶部追加一条记录。
> 格式：`### YYYY-MM-DD HH:MM | 简述` + 改动详情表格。
> 记录顺序：新 → 旧（顶部最新）。

---

### 2026-09-10 | 0~200 起步低速区速度PI恢复（抑制翘头，与开环弹射兼容无冲突）

| 改动 | 文件 | 详情 |
|---|---|---|
| 起步速度PI闭环 | `Motion Control.c` | 1. 恢复实测速度绝对值 `< 200` 的起步低速区判定，左右轮独立按实际编码器转速平滑调用 `g_launch_speed_pid`（MaxOut 限幅 3600，有效抑制静止起步猛加速和翘头）；超过 200 后平滑接入直道 `g_speed_pid` 或专属工况 PI；<br>2. 与开环死加速互不冲突：若启用 `LaunchTime`，开环弹射优先执行；弹射结束或 `LaunchTime=0` 时直接无缝走 0~200 起步速度闭环。 |
| 调参菜单挂载 | `my_menu_demo.c` | 在 `Drive Tune` 菜单中重新挂载 `Launch Spd` 子页（Kp、Ki、MaxI、MaxOut），支持 OLED 屏端直接微调起步低速区 PI。 |

---

### 2026-09-10 | 环岛独立转向PD与速度PI建立、Flash升级v20、菜单与上位机全量同步

| 改动 | 文件 | 详情 |
|---|---|---|
| 独立控制环 | `config.h`/`config.c`/`Motion Control.c` | 1. 建立独立的环岛转向 PD `g_roundabout_steer_pid`（初始默认与弯道一致：Kp=120, Kd=80, MaxOut=5400）；<br>2. 建立独立的环岛专属速度 PI `g_roundabout_speed_pid`（初始默认与弯道一致：Kp=25, Ki=1.2, MaxI=1300, MaxOut=3500）；<br>3. `mc_active_pd()` 与 `mc_active_speed_param()` 在 `MC_ROAD_ROUNDABOUT` 工况下分别独立选用此两套控制器，不再复用/借用弯道实例。 |
| Flash 存储升级 | `flash.c` | 升级 Flash 参数版本至 v20 (`0x00140000`)；扩展 `FLASH_BUF_SIZE` 为 71，分配 `buf[60..63]` 存储环岛转向 PD，`buf[64..67]` 存储环岛速度 PI，校验范围扩充至 68 元素并严格校验范围。 |
| OLED 交互增强 | `my_menu_demo.c` | 在 `Drive Tune` 菜单中新增 `Roundabout` 子页（Cruise, Kp, Kd, MaxOut）与 `Rnd Spd` 子页（Kp, Ki, MaxI, MaxOut），支持独立调参并统一限幅同步。 |
| SD 存档与协议 | `my_menu_demo.c` | 升级 `SD_PROFILE_VERSION` 至 v12 (`0x000Cu`)；`SDProfilePayload` 扩展 7 个 float 字段，`sd_profile_send()` 串口完整输出环岛转向与速度环 PID。 |
| 上位机协议同步 | `host_computer/profile_protocol.py` | `PROFILE_FIELDS` 同步扩展 7 项字段（`roundabout_kp/kd/max_out` 与 `roundabout_speed_kp/ki/max_iout/max_out`），上位机参数读取页面直接显示并支持一键复制。 |

---

### 2026-09-10 | 上位机接口同步与起步死加速目标速度置0

| 改动 | 文件 | 详情 |
|---|---|---|
| 起步目标速度 | `Motion Control.c` | 起步开环固定 PWM 弹射（死加速）期间，`g_target_speed_left` 与 `g_target_speed_right` 直接置 0（不再误赋值为 4300 PWM），确保 SD 记录与上位机回放/波形图中不产生误导性超大目标速度。 |
| 上位机参数协议 | `host_computer/profile_protocol.py` | `PROFILE_FIELDS` 新增 `("roundabout_cruise", "环岛巡航速度", int)`，与 MCU SD 槽位回传协议对齐。 |
| 单片机槽位回传 | `my_menu_demo.c` | 升级 `SD_PROFILE_VERSION` 至 v11 (`0x000Bu`)；`SDProfilePayload` 新增 `roundabout_cruise` 字段（含合法性校验、捕获、应用与 UART3 回传发送）。 |
| 道路类型映射 | `host_computer/sd_record_window.py` / `tools/analyze_run.py` | 道路类型枚举补齐 `6: '环岛'`，上位机离线分析与回放页面可直接将 road_type=6 显示为 "环岛"。 |

---

### 2026-09-10 | 环岛算法移植（8状态机、单向递增、1D零大数组补线、独立巡航与弯道PD）

| 改动 | 文件 | 详情 |
|---|---|---|
| 环岛核心算法 | `roundabout.h`/`roundabout.c` | 独立文件模块：完整实现上位机 8 状态机（单向递增无回退，状态停留防卡死超时保护），上/中/下/出环拐点检测、四点与多点最小二乘直线拟合、上拐点对侧拉线入环、出环拐点拉线出环、直道摆正与拉线直行；采用 1D 原地补线，**零大数组**，全模块静态内存开销仅 28 字节（总 RAM 保持在 80.16%）。 |
| 调度与控制层 | `Motion Control.c`/`Motion Control.h` | 1. 严格时序：环岛处理执行在十字检测之前，环岛激活（状态 1~7）期间完全旁路十字补线与普通弯道归线；<br>2. 道路类型新增 `MC_ROAD_ROUNDABOUT`；<br>3. 控制策略方案三落地：启用独立巡航速度 `g_mc_roundabout_cruise_speed`（默认与弯道一致 420），转向 PD 与速度 PI 复用弯道参数（`g_curve_steer_pid` / `g_curve_speed_pid`）；<br>4. 统一状态结构体新增 `roundabout_state` 与 `roundabout_side`。 |
| 参数配置与存储 | `config.c`/`config.h`/`flash.c` | 1. `config.c`/`config.h` 新增 `g_mc_roundabout_cruise_speed = 420`；<br>2. Flash 存储升级至 v19 (`0x00130000`)，复用空闲槽位 `buf[45]` 保存/加载环岛巡航速度，带数值范围校验（-3000~10000）。 |
| OLED 交互 | `my_menu_demo.c` | 1. `Drive Tune` 菜单新增 `RndCruise` 调参项（步长 5）；<br>2. `Data` 监视页 `disp_road` 实时显示环岛状态与侧向（如 `RND1L`、`RND4R`），一目了然。 |

---

### 2026-09-10 | 起步加速改为开环固定PWM弹射（方案A，不走速度环）

| 改动 | 文件 | 详情 |
|---|---|---|
| 起步控制 | `Motion Control.c` | 方案 A 落地：在 `g_launch_active` 期间，基础推力直接赋值为固定 PWM `g_launch_speed`，完全跳过速度 PI 计算，不计算速度误差与积分；同时叠加直道转向 PD 纠偏（防止跑偏）；弹射倒计时结束清空 PID 状态，由常规速度闭环平稳接管。 |
| 菜单精简 | `my_menu_demo.c` | 由于起步直接使用固定开环 PWM（在 `Speed` 页调 `LaunchSpeed` 占空比与 `LaunchTime` 时间），驱动调参主菜单不再挂载多余的 `Launch Spd` 速度 PI 子页，逻辑统一清爽。 |

---

### 2026-09-10 | 速度环双参数解耦与弯道专属速度PI改造、S弯底层清理

| 改动 | 文件 | 详情 |
|---|---|---|
| 参数体系 | `config.c`/`config.h` | 1. 左/右轮速度环统一调参源 `g_speed_pid`，底层左右轮独立运行实例；<br>2. 新增弯道专属速度PI参数源 `g_curve_speed_pid`（默认 Kp=35, Ki=1.7, MaxI=2000, MaxOut=5000）；<br>3. 注释未使用的 `g_s_curve_steer_pid`。 |
| 控制闭环 | `Motion Control.c` | 1. 策略 B：速度环采用平滑参数更新，彻底移除 `\|speed\| < 150` 低速硬切与 `PID_Clear`，左右轮积分连续无顿挫；<br>2. 5ms 周期根据发车起步/弯道/直道动态选择参数源；<br>3. 修复 `mc_s_window_in()` 恒返回 0，彻底消除因未用S弯时间窗口误跳过十字补线的重大隐患；<br>4. 注释掉所有与 S 弯 steer pid 相关的调用。 |
| OLED 菜单 | `my_menu_demo.c` | 形式二落地：`Drive Tune` 菜单下设立三个独立的参数子页：<br>- `Speed PID`（常规/直道速度PI，调 `g_speed_pid`）；<br>- `Curve Spd`（弯道速度PI，调 `g_curve_speed_pid`）；<br>- `Launch Spd`（起步速度PI，独立成页，调 `g_launch_speed_pid`）。<br>注释掉 `NoSStart`/`NoSEnd` 菜单项及 `s_curve_tune_page`。 |
| Flash 存储 | `flash.c` | 升级 Flash 参数版本至 v18 (`0x00120000`)；复用 `buf[52..55]` 存放 `g_curve_speed_pid`，保持 Flash 布局向后兼容与完整性。 |

---

### 2026-08-18 | 强制弯道区间添加蜂鸣器进出提示

| 改动 | 文件 | 详情 |
|---|---|---|
| 蜂鸣器 | `Motion Control.c` | 新增 `g_force_curve_active` 边沿检测：进入/退出强制弯道区间各响一次 250ms 非阻塞（仅 Auto Run，0,0/无效区间不响），Init/SetMode 复位 |

---

### 2026-08-18 | 新增强制弯道区间（区间内全按弯道处理）

| 改动 | 文件 | 详情 |
|---|---|---|
| 参数 | `config.c`/`config.h` | `g_mc_force_curve_start`/`g_mc_force_curve_end`（默认0,0=关闭，0~25s，OLED步长0.1，含发车等待1s） |
| 控制逻辑 | `Motion Control.c` | `mc_force_curve_in()` 判定（仅 Auto Run 生效）；`mc_update_road_by_auxiliary_lines` 最前强制 `MC_ROAD_CURVE`（弯道速度+弯道PD），清直道计数与S历史；重叠时强制弯道优先 |
| Flash 存档 | `flash.c` | 升级 v14：buf 扩至 48 项，[43]start、[44]end；版本/校验/魔数移至 [45]/[46]/[47] |
| SD 存档 | `my_menu_demo.c` | 版本号保持 v7：payload 末尾新增 `force_curve_start/end`（旧存档缺失字段填 0=关闭），含校验/保存/加载 |
| OLED 菜单 | `my_menu_demo.c` | Speed 页新增 `CrvStart`/`CrvEnd`（步长0.1，显示1位小数） |
| 回传协议 | `my_menu_demo.c` + `host_computer/profile_protocol.py` | 字段 force_curve_start/force_curve_end |

> 行为：区间内（从进入 Auto Run 起计时，含发车等待1s）无论画面为何一律按弯道处理（弯道速度+弯道PD，不识别S弯/长直道/减速区）；区间外照常分类。0,0=关闭。Flash 需重新保存。

---

### 2026-08-18 | S弯可用窗口内禁止十字补线

| 改动 | 文件 | 详情 |
|---|---|---|
| 十字补线 | `Motion Control.c` | `mc_image_process`：运行时刻处于 S 弯可用窗口内时跳过 `DiagonalCrossRepair`（斜入十字）与 `CrossLineRepair`（普通十字补线），`g_cross_active` 恒 0，本帧走普通归线 |

> 行为：S弯窗口 [start,end] 内十字检测与补线完全关闭，S弯识别不被十字误判干扰；窗口外十字补线照常。0,0/无效窗口不影响。

---

### 2026-08-18 | S弯可用窗口：NoS 单参数 → start/end 双参数（OLED可调）+ 蜂鸣器双边沿提示

| 改动 | 文件 | 详情 |
|---|---|---|
| 参数改造 | `config.c`/`config.h` | `g_mc_no_s_seconds` 拆为 `g_mc_no_s_start`（默认12.5）+ `g_mc_no_s_end`（默认25），均 0~25s；start=0且end=0（或end<=start）关闭S弯识别 |
| 控制逻辑 | `Motion Control.c` | 新增 `g_run_ticks`（进入 Auto Run 起 5ms 滴答，含发车等待1s）；S弯仅在窗口 [start,end] 内识别，窗口外/关闭时跳过识别且清零S历史；`mc_s_window_enabled/in` 辅助函数 |
| 蜂鸣器 | `Motion Control.c` | 窗口边沿检测 `g_s_window_active`：进入窗口（解除禁用）与退出窗口各响一次 250ms 非阻塞 |
| Flash 存档 | `flash.c` | 升级 v13：buf 扩至 46 项，[41]start、[42]end；版本/校验/魔数移至 [43]/[44]/[45] |
| SD 存档 | `my_menu_demo.c` | **版本号保持 v7**：payload 末尾 no_s_seconds → no_s_start/no_s_end；`sd_profile_decode` 放宽长度检查（旧存档兼容载入：缺失的 no_s_end 填 0，旧 no_s 值自然落在 start） |
| OLED 菜单 | `my_menu_demo.c` | Speed 页 `NoS` 拆为 `NoSStart`/`NoSEnd`，步长 0.1s，显示 1 位小数 |
| 回传协议 | `my_menu_demo.c` + `host_computer/profile_protocol.py` | 字段 no_s_seconds → no_s_start/no_s_end，上位机槽位读取同步 |

> 行为：S弯仅在 [start,end]（从进入 Auto Run 起计时，含发车等待1s）窗口内识别；窗口外/关闭时不识别。进入与退出窗口各响 250ms。SD 旧存档（仅 no_s_seconds）可直接 Load：旧值自动落在 start，end 补 0（此时窗口无效=关闭S识别），在 OLED 调好 end 后 Save 即补全为新格式，旧数据全程不被破坏。Flash 需重新保存。

---

### 2026-08-16 | 蜂鸣器改非阻塞 + S弯解除提示音（删除测试菜单）

| 改动 | 文件 | 详情 |
|---|---|---|
| 非阻塞驱动 | `my_buzzer.c/.h` | 删除阻塞 beep 与测试页用 API，改为 `buzzer_beep_ms()`（非阻塞）+ `buzzer_tick()`（5ms 驱动自动关）；极性确认为高电平触发 |
| 触发提示 | `Motion Control.c` | 禁S倒计时首次减到 0（本次 Auto Run 第一次解除禁用）时 `buzzer_beep_ms(250)` 响一次；`g_no_s_fired` 防重复；`ControlTick` 任意模式调用 `buzzer_tick()`；`MotionControl_Init` 调 `buzzer_init()` |
| 删除菜单 | `my_menu_demo.c` | 移除 Buzzer Test 测试页与主菜单项（及 include） |

> 行为：Auto Run 发车后 NoS 禁用期结束的瞬间蜂鸣器响 250ms（非阻塞，不卡转向控制），每轮 Auto Run 只响一次。

---

### 2026-08-16 | 参数槽位回传补齐（上位机可见 s_curve/长直道/起步加速/禁S）

| 改动 | 文件 | 详情 |
|---|---|---|
| 单片机发送 | `my_menu_demo.c` | `sd_profile_send` 在 brake_max_out 后追加输出 s_curve_*、long_*、launch_speed、launch_seconds、no_s_seconds（协议字段与 payload 一致） |
| 上位机解析 | `host_computer/profile_protocol.py` | `PROFILE_FIELDS` 新增 15 个字段：S弯道(5)、长直道(5)、起步加速速度/时长(2)、禁S时长(1)，读取参数槽位窗口可显示 |

> 之前：单片机回传仅到 brake_max_out，上位机字段表也不含新参数 → 槽位读取看不到。现已两端同步。

---

### 2026-08-16 | 发车后禁用S弯道（NoS）：进入Auto Run起 N 秒内不识别S弯

| 改动 | 文件 | 详情 |
|---|---|---|
| 新增参数 | `config.c`/`config.h` | `g_mc_no_s_seconds`（默认12.0s，OLED可调0~16，0=不禁用；含发车等待1s） |
| 控制逻辑 | `Motion Control.c` | 进入 AUTO_RUN 置 `g_no_s_ticks_left = seconds×200`（5ms滴答）；超时倒计时旁同步递减；S弯检测处倒计时>0 时跳过识别且清零S历史（防禁用期累计） |
| Flash 存档 | `flash.c` | 升级 v12：buf 扩至 45 项，[41]禁S时长；版本/校验/魔数移至 [42]/[43]/[44] |
| SD 存档 | `my_menu_demo.c` | SD_PROFILE_VERSION 升 v7，payload 新增 `no_s_seconds`，含校验/保存/加载 |
| OLED 菜单 | `my_menu_demo.c` | Speed 页新增 `NoS`（步长0.5s，显示1位小数） |

> 行为：Auto Run 开始后 12 秒内（含发车等待 1 秒）跳过 S 弯识别，本帧按普通道路分类；12s 后恢复。Flash/SD 旧参数需重新保存。

---

### 2026-08-16 | 新增起步加速（Launch）：发车等待1s后固定速度 + 直道PD 持续可调时长

| 改动 | 文件 | 详情 |
|---|---|---|
| 新增参数 | `config.c`/`config.h` | `g_mc_launch_speed`（默认4000）、`g_mc_launch_seconds`（默认1.0s，0=关闭，上限5s） |
| 控制逻辑 | `Motion Control.c` | 发车等待（g_prestart_ticks=200）结束瞬间启动起步加速：`mc_steering_control` 中 base_speed 强制 `g_launch_speed`；分类层强制短直道（转向固定用直道PD）；直道帧计数不累计；持续 `launch_seconds×200` 滴答后结束恢复正常 |
| 复位 | `Motion Control.c` | 超时/出线/重新发车（SetMode/mc_init）复位 `g_launch_active` 与剩余滴答 |
| Flash 存档 | `flash.c` | 升级 v11：buf 扩至 44 项，[39]起步速度、[40]起步时长（秒）；版本/校验/魔数移至 [41]/[42]/[43] |
| SD 存档 | `my_menu_demo.c` | SD_PROFILE_VERSION 升 v6，payload 新增 launch 2 字段，含校验/保存/加载 |
| OLED 菜单 | `my_menu_demo.c` | Speed 页新增 `LaunchSpeed`（步长100）与 `LaunchTime`（步长0.1s） |

> 行为：Auto Run 发车 → 1秒等待（不动电机）→ 起步加速（固定速度4000、直道PD、直道计数不累计）→ 时长到后恢复正常道路控制。Flash/SD 旧参数需重新保存。

---

### 2026-08-16 | 长直道独立 PD 与速度（g_long_pd / long_cruise）

| 改动 | 文件 | 详情 |
|---|---|---|
| 新增参数 | `config.c`/`config.h` | 新增 `g_mc_long_straight_cruise_speed`（默认3700复用直道）与 `g_long_pd`（默认60/70/4000复用直道），可独立调节 |
| 控制使用 | `Motion Control.c` | `mc_active_pd()` 长直道→`g_long_pd`；base_speed 长直道→`g_long_straight_cruise_speed`；短直道仍用 `g_straight_pd`/`g_straight_cruise_speed`；PD 校验/初始化/`mc_clear_all_pd`/ApplyParams 同步新增 |
| Flash 存档 | `flash.c` | 升级 v10：buf 扩至 42 项，[34]长直道速度、[35]~[38]长直道PD；版本/校验/魔数移至 [39]/[40]/[41]；旧存档不再加载 |
| SD 存档 | `my_menu_demo.c` | SD_PROFILE_VERSION 升 v5，payload 末尾新增 long 5 字段，含校验/保存/加载 |
| OLED 菜单 | `my_menu_demo.c` | Drive Tune 新增 "L-Straight" 子页（Cruise + Kp/Kd/Alpha/MaxOut） |

> 行为变化：短直道↔长直道不再共用直道 PD，切换时按 PD 对象变化清理 D 历史。Flash/SD 旧参数需重新保存。

---

### 2026-08-08 | PD 内存管理改进（短/长直道 D 项连续 + 死区清 last_error）

| 改动 | 文件 | 详情 |
|---|---|---|
| 短/长直道不清 PD | `Motion Control.c` | `mc_force_road_type` 改为按 PD 对象是否变化决定是否清理：短直道↔长直道共用 `g_straight_pd` 时保持 D 历史连续，不再每次互切清空 |
| 死区清历史 | `Motion Control.c` | 偏差进入死区时调用 `General_PD_Clear(mc_active_pd())`，同步清零 `last_error`，消除回中瞬间 D 项"0-上次误差"的反向冲击 |

---

### 2026-08-08 | 减速区大/小减速状态保持（修复大减速只生效一帧）

| 改动 | 文件 | 详情 |
|---|---|---|
| 保持逻辑 | `Motion Control.c` | 减速区分支改为"新进入才按前驱直道计数分流，已在减速区内保持原类型"，避免大减速（-300 反转减速）只生效 1 帧后掉回小减速 |
| 上位机同步 | `D:\MRS\host_computer\main.py` | `_update_road_panel` 新增 `frame_road_brake` 逐帧缓存保持状态，回退/重看帧显示一致；`_reset_straight_counter` 同步清空 |

---

### 2026-08-08 | 双板引脚配置统一管理（board_config.h）

| 改动 | 文件 | 详情 |
|---|---|---|
| 新增 | `v3/code/board_config.h` | 两套硬件方案引脚集中管理：第一套=胡子晨板子（BOARD_VER_A）、第二套=裸片专用（BOARD_VER_B），改开关宏即切换 |
| 修改 | `my_sd_card.h` | SD SPI 号/引脚/CS 改为引用 BOARD_SD_*（修复原外设号 SPI_2 与 SPI1_MAP1 引脚不匹配、MOSI/MISO 定义颠倒） |
| 修改 | `zf_device_oled.h` | OLED D0/D1/RES/CS/DC 改为引用 BOARD_OLED_*（软 SPI） |
| 修改 | `zf_device_imu660ra.h` | IMU SPI 号/引脚/CS 改为引用 BOARD_IMU_*（修复原外设号 SPI_3 与 SPI2_MAP0 引脚不匹配） |
| 修改 | `menu.h` | KEY MKEY_1~6 改为引用 BOARD_KEY_* |

---

### 2026-08-08 | 新增摄像头初始化诊断页面 (CAM Diag)

| 改动 | 文件 | 详情 |
|---|---|---|
| 替换 UART RX Test | `my_menu_demo.c` | 新增 `camera_diag_page()` 分步检测 SCCB(IIC)→UART5→DVP 数据口，显示每步结果与硬件排查建议 |
| 菜单注册 | `my_menu_demo.c` | `" UART RX Test"` → `" CAM Diag"` |
| 删除无用宏 | `my_menu_demo.c` | 删除 `UART_RX_TEST_BAUD` |

---

### 2026-08-08 | 电机测试速度调整

| 改动 | 文件 | 详情 |
|---|---|---|
| MOTOR_TEST_SPEED | `my_menu_demo.c` | 1500 → 5000（50% 占空比） |

---

### 2026-08-08 | 运动控制默认参数调整（第四轮）

| 改动 | 文件 | 详情 |
|---|---|---|
| 默认值 | `config.c` | straight=3400、short=500、curve=2900、aim_row=33、auto_run_timeout=14 |

---

### 2026-08-08 | 运动控制默认参数调整（第三轮）

| 改动 | 文件 | 详情 |
|---|---|---|
| 默认值 | `config.c` | straight=3500、auto_run_timeout=13、track_threshold=150；straight PD Kp=55/Kd=60；short Kp=95；curve Kp=100/Kd=140.5 |

---

### 2026-08-08 | 巡航速度允许负值（下限 -3000）

| 改动 | 文件 | 详情 |
|---|---|---|
| 运行钳位 0→-3000 | `Motion Control.c` | `ApplyParams` 三个 cruise 下限、`mc_steering_control` 的 base_speed 下限全部放开到 -3000（负数=基础反转/后退驱动） |
| 存档校验 0→-3000 | `flash.c`、`my_menu_demo.c` | Flash/SD 槽位校验同步放宽，旧存档（非负）不受影响、无需重新保存 |

---

### 2026-08-08 | 运动控制默认参数调整（第二轮）

| 改动 | 文件 | 详情 |
|---|---|---|
| 默认值 | `config.c` | straight=3900、curve=2800；straight PD Kp=65/Kd=70；short/curve PD Kp=91、short MaxOut=5200→5400 |

---

### 2026-08-08 | 上位机与 MCU 十字补线参数对齐

| 改动 | 文件 | 详情 |
|---|---|---|
| 下拐点稳定阈值 5→3 | `Scene_optimization_algorithm.c` | `FindLeftDownCornerFromUp`/`FindRightDownCornerFromUp` 连续两行稳定阈值 `<5`→`<3`（与上位机一致，十字识别更严格） |
| 补线停止行数 5→10 | `Scene_optimization_algorithm.c` | `SC_UPPER_STOP_VALID_ROWS` 5→10（与上位机 `upper_cross_stop_valid_rows=10` 一致，近端真实边界段保留更多） |

### 2026-08-08 | 删除 3×3 均值滤波（MCU 与上位机同步）

| 改动 | 文件 | 详情 |
|---|---|---|
| 上位机去滤波 | `D:\MRS\host_computer\algorithms\mycar_algorithm.py` | 删除 `_mean_filter`，Otsu/搜线直接用原图；`tools/analysis/analyze_cross.py`、`analyze_frame167.py` 同步 |
| MCU 滤波停用标注 | `General_algorithm.c` | `AverageFilter3x3` 无调用者（帧率考虑），保留函数但注释说明已停用 |

### 2026-08-08 | 死代码清理

| 改动 | 文件 | 详情 |
|---|---|---|
| 删除 `motor_get_pwm_duty` | `motor.c/h` | 无调用者 |
| 删除 `LeastSquaresFit` | `General_algorithm.c/h` | 已被"交点行号锁定法"取代（现用 `mc_fit_edge_slope`） |
| 删除 test 页整链 | `my_menu_demo.c/h`、`menu.c/h` | `test_page`/`demo`/`demo_sd_ready`/`demo_save_to_sd`/`demo_load_from_sd`/`DEMO_SD_MAGIC`/`add_title`（test 页无菜单入口，main 从不调用） |

### 2026-08-08 | 运动控制默认参数调整

| 改动 | 文件 | 详情 |
|---|---|---|
| 默认值 | `config.c` | straight=3600、short=0、curve=2700、aim_row=35、curve_row_threshold=52；short/curve PD：Kp=90、Kd=130（MaxOut 5200/5400 不变） |

### 2026-08-08 | 文档清理

| 改动 | 文件 | 详情 |
|---|---|---|
| 删除失效文档 | `D:\MRS\host_computer\README.md`、`D:\MRS\host_computer\docs\智能车项目聊天交接总结.md` | 内容与当前算法完全不符（旧 Otsu 分块/窗口搜索体系） |
| 重写 | `CONTEXT.md` | 更新为当前算法、菜单、参数状态 |

---

### 2026-07-31 | 内部静态默认值与 config.c 对齐

| 改动 | 文件 | 详情 |
|---|---|---|
| 同步默认值 | `Motion Control.c` | 内部静态变量与 config.c 对齐：直道2800/短直2200/弯道1900、AimRow 35→31、TrackTH 170→150、DeadZone 5→2、DevAlpha 0.4→1.0（阈值/GyroKd 已同步过）。 |

---
### 2026-07-31 | GyroKd 默认值 2 → 6

| 改动 | 文件 | 详情 |
|---|---|---|
| 默认值 | `config.c` / `Motion Control.c` | `g_mc_gyro_kd` 2→6，内部 `g_gyro_kd` 3→6（统一）。 |
| 生效方式 | — | 若 Flash 有旧参数，Drive 页直接调 GyroKd 到 6 后 Save。 |

---
### 2026-07-31 | 陀螺仪滤波删除：Z轴角速度直接用原始值

| 改动 | 文件 | 详情 |
|---|---|---|
| 删除低通滤波 | `Motion Control.c` | `g_gyro_z` 不再做一阶低通（原 α=0.5），直接取 `imu660_data.gyro_z` 原始值，响应更快。 |
| 删除宏 | `Motion Control.h` | 删除 `MC_GYRO_LPF_ALPHA`。 |

---
### 2026-07-31 | 道路类型阈值调整为 0.4 / 0.9

| 改动 | 文件 | 详情 |
|---|---|---|
| 默认阈值 | `config.c` | `g_mc_short_threshold` 0.45→0.4，`g_mc_curve_threshold` 保持 0.9。分类：\|slope\|<0.4 直道；0.4≤\|slope\|<0.9 短直道；≥0.9 弯道。 |
| 内部默认值统一 | `Motion Control.c` | 内部 `g_short_threshold`/`g_curve_threshold` 默认值 0.15/0.55 → 0.4/0.9（与 config 一致，运行时本就由 ApplyParams 覆盖）。 |
| 生效方式 | — | 若 Flash 有旧参数，可在 OLED Drive 页直接调 ShortTH/CurveTH 到 0.4/0.9 后 Save。 |

---
### 2026-07-31 | OLED 新增 ShortTH 阈值调节

| 改动 | 文件 | 详情 |
|---|---|---|
| 新增菜单项 | `my_menu_demo.c` | Drive 页新增 `ShortTH`（g_mc_short_threshold），与 `CurveTH` 步长/格式一致（0.05，显示 0.00 格式）。页面 6→7 项，仍不超过每屏 8 行。 |
| 当前阈值 | `config.c` | short=0.45、curve=0.9：\|slope\|<0.45 直道；0.45≤\|slope\|<0.9 短直道；≥0.9 弯道。 |

---
### 2026-07-31 | 十字不再强制直道：斜率统一决定道路类型

| 改动 | 文件 | 详情 |
|---|---|---|
| 拟合时机调整 | `Motion Control.c` | 斜率拟合从"非十字分支"移到十字补线之后统一执行：十字帧用补线后的中线、非十字帧用归线前真实中线。 |
| 删除强制直道 | `Motion Control.c` | 十字补线成功不再 `mc_force_road_type(直道)`，道路类型统一按斜率分类。 |
| 每帧立即切换 | `Motion Control.c` | 删除 `mc_update_road_type` 连续3帧确认，改为每帧 `mc_force_road_type` 立即切换（类型变化时清 PD 历史）。 |
| 清理宏 | `Motion Control.h` | 删除 `MC_ROAD_CONFIRM_FRAMES`（不再需要）。 |
| 文档 | `CONTEXT.md` | 更新"弯道判定"为当前三道路类型 + 斜率分类机制。 |

---
### 2026-07-31 | 清理废弃的"正向找下拐点"函数

| 改动 | 文件 | 详情 |
|---|---|---|
| 删除旧函数 | `Scene_optimization_algorithm.c` / `.h` | 删除 `FindLeftDownCorner`、`FindRightDownCorner` 及声明（新流程用 FromUp 反向搜索，不再被调用）。 |
| 上位机同步 | `D:\MRS\host_computer\algorithms\mycar_algorithm.py` | 删除 `_find_left_down`、`_find_right_down`。 |
| 回归验证 | — | 537 帧测试：十字触发 112 帧正常；发现 16 帧十字补线左右边界轻微交叉（≤5像素），与本次清理无关，源自拐点搜索改序后的触发增多。 |

---
### 2026-07-31 | 删除 sc_guai 弯道保护

| 改动 | 文件 | 详情 |
|---|---|---|
| 删除弯道保护 | `Scene_optimization_algorithm.c` | 删除 `SetCurveMode()` 函数、`sc_guai` 变量，四拐点/混合补线触发条件去掉 `!sc_guai`（原接口无调用方，恒为 0，行为不变）。 |
| 删除接口 | `Scene_optimization_algorithm.h` | 删除 `SetCurveMode` 声明。 |

---
### 2026-07-31 | 单上拐点补线停止条件：连续3行 → 4行

| 改动 | 文件 | 详情 |
|---|---|---|
| 停止行数 3→4 | `Scene_optimization_algorithm.c` | `SC_UPPER_STOP_VALID_ROWS` 3→4：只有上拐点的混合补线，向近车补线时遇到连续4行真实边界才停止。 |
| 上位机同步 | `D:\MRS\host_computer\algorithms\mycar_algorithm.py` | `upper_cross_stop_valid_rows` 已同步为 4。 |

---
### 2026-07-31 | 左右坐标统一：搜线函数内部直接按小车视角输出

| 改动 | 文件 | 详情 |
|---|---|---|
| 搜线内部镜像 | `General_algorithm.c` | `LongestWhiteColumnSearch` 不再输出数组坐标系。左最长白列从右→左扫（取数组大列号侧）、右最长白列从左→右扫（取数组小列号侧）；左边界=小车左=数组大列号侧，兜底 width-1(187)；右边界=小车右=数组小列号侧，兜底 0；有效判定改为 `left > right`。 |
| 删除冗余交换 | `Motion Control.c` | 搜线后左右交换整段删除，`g_left_edge/g_right_edge/g_boundary_*/g_*_max_white_count` 直接就是小车视角。 |
| 归线默认值 | `Scene_optimization_algorithm.c` | `BoundaryReturnLineRepair` 默认值对应小车视角：左=187、右=0。 |
| 宽度筛选修正 | `Scene_optimization_algorithm.c` | `repair_cross_center` 赛道宽度改用绝对值。 |
| 接口说明 | `General_algorithm.h` | `LongestWhiteColumnSearch` 声明处补充小车视角左右约定说明。 |
| 上位机同步 | `D:\MRS\host_computer\algorithms\mycar_algorithm.py` | `_scan_edges()` 改为内部按小车视角镜像输出（左=数组大列号侧、右=数组小列号侧），`process()` 删除 `mcu_left = array_right` 交换；`_repair_center_by_fit` 宽度筛选改绝对值（与 MCU `sc_abs` 对齐）。 |
| 上位机分析脚本 | `D:\MRS\host_computer\analyze_cross.py` / `analyze_frame167.py` | 同步删除搜线后的左右交换。 |
| 坐标系文档 | `CONTEXT.md` | 约定：**所有"左/右"默认指小车实际左右**；小车左边界=图像数组右边（大列号侧）找出的边界；搜线内部已镜像，调用方无需再交换。 |


| 改动 | 文件 | 详情 |
|---|---|---|
| 二值图修正 | `sd_record.c` | 记录图像由“灰度非零”改为按每帧 Otsu 阈值打包，确保回放为真实黑白赛道。 |
| 目标行记录 | `sd_record.c` | 使用运行数据原预留字节记录实际 `AimRow`，帧长度、偏移和协议版本保持不变。 |
| 上位机接收器 | `D:\MRS\host_computer\sd_record_protocol.py` / `sd_record_window.py` | 新增 UART3 640000 接收、断包累计、头/帧 CRC32 校验、原始数据及 BMP/CSV/JSON 存档。 |
| 上位机入口 | `D:\MRS\host_computer\main.py` | 主界面新增“SD 记录回放”入口，支持逐帧播放、180°显示、边界/中线/目标行及控制数据同步展示。 |
| 回放波特率 | `sd_record.h` / 上位机接收窗口 | UART3 回放恢复为 640000；完成串口同步修复后使用高速传输，满 2000 帧理论上传约 1 分钟。 |
| 串口同步修复 | `D:\MRS\host_computer\sd_record_window.py` | 串口实际打开后才允许 MCU Playback；清除旧缓存并自动搜索、校验 `SRUN`；修复后台异常信息未显示的问题。 |
| 回放闪退修复 | `D:\MRS\host_computer\sd_record_window.py` | 修复帧滑块与加载函数互相触发造成的递归；已用真实 128 帧记录验证首帧渲染和下一帧切换。 |

### 2026-07-27 | PWM 精度升级：全部 ×100 统一为 0~10000 范围

| 改动 | 文件 | 详情 |
|---|---|---|
| PWM 精度提升 | motor.c/h | motor_set_speed 范围 -100→±10000，pwm_duty 直接输出（去掉 ×100），uint8→uint16 |
| 电机上限调整 | Motion Control.h | MC_MOTOR_LIMIT 50→5000 |
| 默认值 ×100 | config.c | Cruise=3100, Kp=65.0, Kd=85.0, MaxOut=5000, DeadZone/AimRow/TrackTH 不变 |
| 转向控制适配 | Motion Control.c | clamp/clamp_i16 限幅自动跟随 MC_MOTOR_LIMIT=5000，SetMotorTest 适配新范围 |
| OLED 步长调整 | my_menu_demo.c | Cruise 步长 50, Kp/Kd 步长 5.0, MaxOut 步长 100, MOTOR_TEST_SPEED=1500 |
| Flash 版本升级 | flash.c | 版本号 0x00020000→0x00030000，验证范围 ×100，旧数据自动作废 |

### 2026-07-27 | 不对称差速转向 + OLED 可调外/内轮系数 + Data 页显示外轮

| 改动 | 文件 | 详情 |
|---|---|---|
| 不对称差速公式 | Motion Control.c | 外轮×OuterGain(默认0.8)、内轮×InnerGain(默认1.3)，缩小转弯半径 |
| 新增参数 | config.c/h | g_mc_outer_gain=0.8f, g_mc_inner_gain=1.3f，OLED 可调 |
| 外轮方向检测 | Motion Control.c/h | g_outer_wheel: 0=直行, 1=左轮外轮(右转), 2=右轮外轮(左转) |
| Speed Tune 页扩展 | my_menu_demo.c | 新增 OuterGain(float, 步长0.1) 和 InnerGain(float, 步长0.1) |
| Data 页新增 | my_menu_demo.c | 新增 OuterWheel 实时显示当前外轮 |
| ApplyParams 同步 | Motion Control.c | 外/内轮系数限幅 0.1~3.0 后同步到内部变量 |

### 2026-07-25 23:00 | 统一模式架构 + 摄像头纯PD + 全面注释

| 改动 | 文件 | 详情 |
|---|---|---|
| 统一模式枚举 | Motion Control.h | MC_MODE_IDLE/AUTO_RUN/CAMERA_PREVIEW/MOTOR_TEST/MONITOR，替代多个布尔标志 |
| 统一SetMode接口 | Motion Control.c/h | 替代之前 Enter/Exit 零散接口，切换前自动停电机+清PD |
| 统一GetStatus接口 | Motion Control.c/h | 一次读取全部运行状态（偏差/姿态/PD输出/电机/阈值等） |
| 摄像头纯PD控制 | config.c | Kp=0.50, Kd=0.30, alpha=0.30, max_out=50，无IMU参与 |
| 删除坡道补偿 | Motion Control.c | 删除 pitch 坡道速度补偿 |
| 删除KSteer/CurveGain/Dcl | config.c/h/flash.c | 旧弯道参数已移除，Flash版本号升至0x00010006 |
| 图像处理提取 | General_algorithm.c/h | 3×3滤波/Otsu/最长白列搜线独立为可调用函数 |
| 手动参数移入.h | Motion Control.h | MC_MOTOR_LIMIT/MC_OUT_TRACK_ROWS/MC_GYRO_LPF_ALPHA |
| 出线检测改为整行平均 | Motion Control.c | 近车3行像素总平均值 vs TrackTH |
| 丢线完全停+锁定 | Motion Control.c | motor_stop_all + g_auto_run_locked，需退出重进 |
| SD失败跳过 | main.c | SD init/read 失败不再卡死，显示"skip SD" |
| TIM2 10ms→5ms | main.c | pit_ms_init(TIM2_PIT,5)，超时倒计时同步×200 |
| 删除TIM3 | main.c/isr.c | 空中断处理已删除 |
| 添加全面中文注释 | Motion Control.c/h / main.c / isr.c | 所有公共接口+内部函数+关键逻辑 |

### 2026-07-25 18:00 | 丢线完全停车

| 改动 | 文件 | 详情 |
|---|---|---|
| 丢线→完全停止 | Motion Control.c | 原来 base_speed=0 但 steer 仍输出导致原地转圈；改为直接 return + motor_stop_all |

### 2026-07-25 17:45 | Auto Run 超时计时 + RunTime 可调参数

| 改动 | 文件 | 详情 |
|---|---|---|
| 新增 g_mc_auto_run_timeout | config.c/h | 默认 8 秒，OLED Speed Tune 可调（1~120 秒） |
| 超时倒计时逻辑 | Motion Control.c | ControlTick 每次 10ms 递减，归零时停止电机 + 设 timed_out 标志 |
| 超时后禁止重新开启 | Motion Control.c/my_menu_demo.c | IsAutoRunTimedOut 检查 → auto_run_operate 拒绝 ON，必须退出重进 |
| 新增 RunTime OLED 参数 | my_menu_demo.c | Speed Tune 页新增，步长 1 秒 |
| Flash 存储扩展 8→9 元素 | flash.c | buf[5]=auto_run_timeout，版本号 0x00010005 |
| 退出页面清除超时标志 | main.c | 离开 Auto Run 页时调用 ClearAutoRunTimeout |

### 2026-07-25 17:30 | Auto Run 菜单开关

| 改动 | 文件 | 详情 |
|---|---|---|
| 新增 auto_run_operate 回调 | my_menu_demo.c | 开关 ON→EnterAutoRun，OFF→ExitAutoRun |
| 新增退出页面自动停止 | main.c | 离开 Auto Run 子页面时调用 ExitAutoRun + 关开关 |
| 新增 #include | main.c | 引入 my_menu_demo.h 以访问 auto_run_page/g_auto_run_switch |

### 2026-07-25 16:40 | 摄像头硬件裁剪70行 + 弯道二元判定

| 改动 | 文件 | 详情 |
|---|---|---|
| MT9V03X_H 120→70 | zf_device_mt9v03x_dvp.h | 摄像头硬件直出 70 行，省 ~19KB RAM |
| 删除 MC_PROC_H 宏 | Motion Control.h/c, my_menu_demo.c | 全部替换为 MC_IMAGE_H，统一单套宏 |
| 弯道三档→两档 | Motion Control.c | 旧：直道×1.0/中弯×1.5/急弯×2.0 → 新：直道×1.0/弯道×1.4 |
| 弯道宏简化 | Motion Control.c | 6 个宏合并为 2 个：MC_CURVE_THRESH(15) + MC_CURVE_GAIN(1.4) |

---

### 2026-07-25 01:50 | 算力优化 + OLED 翻转 + 编译错误修复

| 改动 | 文件 | 详情 |
|---|---|---|
| 新增 MC_PROC_H=70 | Motion Control.h | 算法只处理 70 行，节省 ~42% 算力 |
| 滤波/Otsu/搜线循环 | Motion Control.c | 5 处 MC_IMAGE_H → MC_PROC_H |
| OLED 垂直翻转 | zf_device_oled.c/h | 新增 oled_show_gray_image_flip()，row 0 显示在底部 |
| 修复编译错误 | Motion Control.c | MC_STEER_DEADZONE_DEF / MC_GYRO_LPF_ALPHA 移到文件顶部 |
| 修复链接错误 | my_menu_demo.c | 翻转函数移入 OLED 库（原调用 static 私有函数） |
| 修复 flash.c | flash.c | g_mc_curve_slow → g_mc_out_track_rows |
| 参数改名 | my_menu_demo.c | NearRows → TargetRow（OLED 不支持中文） |

---

### 2026-07-25 00:30 | 转弯分段 + 死区 + 陀螺滤波

| 改动 | 文件 | 详情 |
|---|---|---|
| 曲率转向增益 | Motion Control.c | row30 vs row60 中线差：急弯×2.0、中弯×1.5、直道×1.0 |
| 删除降速逻辑 | Motion Control.c | 不再 base -= |dev|×Slow/100，改为放大 steer |
| 删除 g_mc_curve_slow | config/flash/Motion Control/my_menu_demo | 参数体系清理 |
| 转向死区 | Motion Control.c, config, my_menu_demo | 新增 g_mc_steer_deadzone，OLED 可调 |
| 陀螺仪低通滤波 | Motion Control.c | g_gyro_z 加一阶低通（α=0.3） |

---

### 2026-07-25 00:00 | 摄像头旋转 180° 适配

| 改动 | 文件 | 详情 |
|---|---|---|
| col_white_count 扫描方向 | Motion Control.c | 从底部向上 → 从顶部向下 |
| 有效行范围 | Motion Control.c | H-count → count |
| 搜线条件 | Motion Control.c | row >= valid_start → row < valid_end |
| 偏差取行 | Motion Control.c | H - near_rows → near_rows - 1 |
| 差速符号 | Motion Control.c | 翻回 left = base + steer, right = base - steer |

---

### 2026-07-24 23:00 | 出线逻辑重写

| 改动 | 文件 | 详情 |
|---|---|---|
| 出线判定改区域扫描 | Motion Control.c | 从"同列连续白点≥5"改为"扫 row 0~N-1 任意位置有白点" |
| 新增 OutTrack 参数 | config, Motion Control, my_menu_demo | OLED 可调，默认 3 |
| 默认值调整 | config.c | OutTrack 5 → 3 |

---

### 2026-07-24 14:00 | 单行偏差 + 转向修正

| 改动 | 文件 | 详情 |
|---|---|---|
| 偏差从平均改单行 | Motion Control.c | 只取底部第 g_near_rows 行中线，不再多行平均 |
| 转向方向修正 | Motion Control.c | left = base + steer, right = base - steer |
| NearRows 默认 55→35 | config.c | |
| flash.c 下限 5→1 | flash.c | NearRows 验证下限放宽 |
