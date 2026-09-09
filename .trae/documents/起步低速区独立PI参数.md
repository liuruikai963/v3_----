# 起步低速区独立 PI 参数方案

## Context（为什么改）
小车在 Auto Run 起步时会"翘头"，原因是起步阶段速度环 PID 输出过大（给的 PWM 太猛）。
现有左右速度环共用一套 PI（`g_left_speed_pid`/`g_right_speed_pid`，且 OLED 统一调节、左右参数一致），
无法在起步低速区单独压低输出。

目标：当编码器实测速度落在低速区间（0~150）时，速度环改用一套**独立的起步 PI 参数**，
方便在 OLED 上专门调节起步阶段的 Kp/Ki/MaxI/MaxOut，抑制翘头。

## 已确认的设计决策
- **切换时机**：按当前实测编码器速度切换（任一轮速度在 0~150 用起步 PI，超过切回正常 PI）
- **存储方式**：起步 PI **左右统一一套**（调节同步到左右两个实例，参数一致）

## 方案要点

### 1. 新增起步 PI 全局变量（config.h / config.c）
- 新增 `tagPID_T g_launch_speed_pid`（参数源，OLED 绑定这套，左右共享）
  - 默认值建议套用正常 PI 的起步版本（初值可先复制 `g_left_speed_pid`，后续实车调）
- 注意：`PID_Location_Calculate` 需要独立状态，所以**参数源一套，但运行实例需左右各一**。

### 2. Motion Control 内实现双实例 + 低速切换
在 `Motion Control.c` 增加静态起步 PID 实例：
```c
static tagPID_T g_launch_left_pid;
static tagPID_T g_launch_right_pid;
```
- 在 `MotionControl_ApplyParams()`：限幅 `g_launch_speed_pid` 四字段 → `PID_Update(&g_launch_left_pid/right_pid, ...)`（用同一套 `g_launch_speed_pid` 参数）。
- 在巡线速度环 [L641-644]：每帧按实测速度选 PID：
```c
// 起步低速区（绝对值<150）用起步PI，否则正常PI；切换时 Clear 防跳变
bool use_l = (g_encoder_left_speed$  > -150 && < 150) // 实际用 int16 判定
left_pi_out = PID_Location_Calculate(&g_launch_left_pid 或者 &g_left_speed_pid, ...)
```
- 切换边界（如从低速→高速）需 `PID_Clear` 被选中的 PID 实例，避免积分/输出跳变。
- 起步 PI 也用绝对值判定（正转0~150、反转对称），即 `|speed| <= 150`。

### 3. OLED Speed PID 页新增"起步PI"入口（my_menu_demo.c）
在现有 `speed_pid_page`（[L1159-1167]）增加一套起步参数，或新增子页。参考现有绑定：
```c
add_value_float_format(&speed_pid_page, "LaKp", &g_launch_speed_pid.fKp, 0.05f, 2, 2, launch_pid_changed);
...
```
- 定义 `launch_pid_changed()` 回调：改 `g_launch_speed_pid` → 同步到左右两个起步实例 → `MotionControl_ApplyParams()`（仿现有 `speed_pid_changed`，[L729-736]）。

### 4. Flash 持久化（flash.c）
- 布局新增 4 字段存储 `g_launch_speed_pid`（Kp/Ki/MaxIout/MaxOut）
- 起步 PI 放在 `buf[56]~[59]`，版本/校验/魔数顺延至 `buf[60]/[61]/[62]`，`FLASH_BUF_SIZE=63`
- checksum 范围 `i < 60`（覆盖参数 0~59）；`FLASH_PARAM_VERSION` 升级至 v17（0x00110000）
- 更新 flash.c 顶部布局注释
- 加载段读 `buf[56..59]`；保存段写 `g_launch_speed_pid` 四字段，头三字节写 `[60]/[61]/[62]`
- `mc_param_values_valid()` 增加对 `g_launch_speed_pid` 四字段的范围校验

### 5. SD 存档（my_menu_demo.c）
- `SDProfilePayload` 增加 `launch_speed_kp/ki/max_iout/max_out` 4 字段
- 捕获/加载/范围校验补上这 4 字段
- `SD_PROFILE_VERSION` 0x0009→0x000A

## 落地状态（完成）
- config.h / config.c：`g_launch_speed_pid` 声明+定义 ✅
- Motion Control.c：`g_launch_left/right_pid` 双实例 + 低速切换 + ApplyParams 限幅同步 ✅
- my_menu_demo.c：OLED Speed PID 页新增 LaKp/LaKi/LaMaxI/LaMaxOut 入口 + `launch_pid_changed` 回调 ✅
- flash.c：扩容 63、版本 v17、校验 i<60、布局注释、读写 ✅
- my_menu_demo.c SD：add launch_speed_* 4 字段、版本 v10 ✅

## 修改文件清单
- `config.h` / `config.c`：声明+定义 `g_launch_speed_pid`
- `Motion Control.c`：`g_launch_left/right_pid`、切换逻辑、ApplyParams
- `my_menu_demo.c`：OLED 起步 PI 入口 + 回调 + SD 字段
- `flash.c`：4 字节扩容、版本升级、布局注释

## 验证
1. 编译无错（重点 flash.c 扩容后 checksum 与 BUF_SIZE 一致）
2. OLED Drive Tune → Speed PID 页能看到"起步PI"参数可调，且改动后左右起步实例同步
3. Flash 保存/加载正常（版本升级后需重新保存一次）
4. SD 存档能写入/读出/发送起步PI字段
5. 实车：Auto Run 起步时若翘头，用 OLED 调小起步 Kp/Ki 观察改善