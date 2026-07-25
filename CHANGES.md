# 变更日志 (CHANGES.md)

> **更新规则**（自动触发）：
> 每次对算法、控制逻辑、参数体系、硬件配置进行重大修改后，**必须**在本文件顶部追加一条记录。
> 格式：`### YYYY-MM-DD HH:MM | 简述` + 改动详情表格。
> 记录顺序：新 → 旧（顶部最新）。

---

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
