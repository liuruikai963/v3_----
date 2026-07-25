/*
 * Motion Control.c
 *
 * 三轮智能车运动控制模块（简化版）
 *   - 全局大津法（Otsu）二值化
 *   - 从中心向两侧寻线
 *   - 中线 = (左 + 右) / 2
 *   - 偏差 P 控制 + 陀螺仪阻尼 + 坡道补偿
 */

#include "Motion Control.h"
#include "config.h"
#include "motor.h"
#include "Scene_optimization_algorithm.h"

// 编译期常量（必须在文件顶部定义，供静态变量初始化使用）
#define MC_STEER_DEADZONE_DEF (3)     // 转向死区默认值（像素），偏差绝对值 < 此值不转
#define MC_GYRO_LPF_ALPHA     (0.3f)  // 陀螺仪一阶低通滤波系数（越小越平滑）

// 控制参数默认值
static int16   g_cruise_speed = 25;
static float   g_k_steer      = 0.45f;
static int16   g_near_rows    = 35;      // 取顶部第几行（单行）算偏差
static int16 g_out_track_rows = 5;     // 出线检测行数，代码修改（非 OLED）
static uint8 g_track_threshold = 170;   // 出线检测像素平均值阈值
static int16   g_steer_deadzone = 5;    // 转向死区

// 图像 — 公开给 Scene 模块读取
int16 g_left_edge[MC_IMAGE_H];
int16 g_right_edge[MC_IMAGE_H];
int16 g_center_line[MC_IMAGE_H];
uint8 g_boundary_left[MC_IMAGE_H];    // 逐行：左边界是否由跳变找到（1=是）
uint8 g_boundary_right[MC_IMAGE_H];   // 逐行：右边界是否由跳变找到（1=是）
int16 g_left_max_white_count;         // 左最长白列长度，供十字拐点限制搜索范围
int16 g_right_max_white_count;        // 右最长白列长度，供十字拐点限制搜索范围
static int16 g_deviation;           // 滤波后偏差
static int16 g_raw_deviation;       // 原始偏差
static uint8 g_line_valid;
static float g_curve_gain = 1.1f;   // 弯道转向增益（OLED 可调）
static float g_curve_speed_coef = 0.7f; // 弯道减速系数（OLED 可调）
static int16 g_curve_degree;         // row30/60 中线差（供 OLED Data 页显示）
static uint8 g_near_avg;             // 近处 OutTrack 行的像素平均值（供出线测试页显示）


// ==================== 转向控制 ====================

#define MC_K_DAMP            (0.04f)
#define MC_MAX_STEER         (70.0f)
#define MC_PITCH_THRESH_UP   (5.0f)
#define MC_PITCH_THRESH_DOWN (-5.0f)
#define MC_PITCH_COMP_UP     (15)
#define MC_PITCH_COMP_DOWN   (10)
#define MC_DEV_THRESH        (18)

// 曲率检测（基于 row30 与 row60 的中线差值）
// 判定逻辑：|row30中线 - row60中线| > 阈值 → 弯道 → 转向增益放大
#define MC_CURVE_THRESH      (15)    // 弯道判定阈值（像素），差值超过此值视为弯道

// 电机输出限幅
#define MC_MOTOR_LIMIT       (50)    // 电机最终输出上限（含等比压缩阈值）
#define MC_CURVE_NEAR_ROW    (30)    // 近处行号（估算曲率）
#define MC_CURVE_FAR_ROW     (60)    // 远处行号（估算曲率）

// IMU
static float g_roll, g_pitch, g_yaw;
static float g_gyro_z;

// 电机
static int16 g_motor_left;
static int16 g_motor_right;
static volatile uint8 g_motor_test_mode; // 1=测试模块独占 PWM，巡线不得覆盖输出
static volatile uint8 g_camera_preview_mode; // 1=只处理并显示图像，禁止电机控制
static volatile uint8 g_steer_test_mode;    // 1=转向测试模式，强制使用指定偏差
static int16     g_steer_test_dev;          // 转向测试时使用的偏差值
static volatile uint8 g_auto_run_mode;      // 1=自动巡线模式，允许电机输出
static int16 g_auto_run_timeout = 8;       // 自动巡线超时时间（秒），OLED 可调
static int16 g_auto_run_ticks_left = 0;    // 10ms 滴答倒计时，0=不计时
static volatile uint8 g_auto_run_locked;  // 1=巡线已锁（超时或出线），需退出重进才解锁
static uint8 g_motor_output_disabled;    // 1=只计算不输出到电机（Data 页显示用）

// 控制算法和 OLED 共用这一份“滤波后灰度图 + 大津阈值”。
// 放在静态区，避免在函数栈上分配 188×120 字节导致栈溢出。
static uint8 g_processed_image[MC_IMAGE_H][MC_IMAGE_W];
static uint8 g_otsu_threshold = 128;

// --- clamp ---
static int16 clamp_i16(int16 v, int16 lo, int16 hi) {
    return v < lo ? lo : v > hi ? hi : v;
}

// ==================== 图像处理 ====================

/*
 * mc_image_process() —— 用摄像头图像计算车道偏差
 *
 * 摄像头拍到的图像：mt9v03x_image[行][列]
 *   一行有 188 个像素（0 ~ 187），共 120 行
 *   每个像素是一个灰度值 0~255（0=全黑, 255=全白）
 *
 * 输出：g_deviation（偏差）
 *   正 = 车偏左（中线偏右），负 = 车偏右（中线偏左）
 *   0 = 完美居中
 */
static void mc_image_process(void) {
    int16 row, col;              // row=行号, col=列号
    uint32 hist[256] = {0};      // 直方图：hist[灰度值] = 该灰度值的像素个数

    // ─────────── 第一步：3×3 均值滤波 ───────────
    // 作用：去掉摄像头噪声，让图像更平滑
    // 做法：每个像素取它自己和周围 8 个邻居的平均值
    for (row = 0; row < MC_IMAGE_H; row++) {
        for (col = 0; col < MC_IMAGE_W; col++) {
            uint32 sum;
            // 边缘像素（第0行/列 或 最后一行/列）没有完整的邻居，直接用原始值
            if (row == 0 || row == MC_IMAGE_H - 1 || col == 0 || col == MC_IMAGE_W - 1) {
                // 后面统一除以9，因此边缘原值先乘9，结果仍等于原始灰度。
                sum = (uint32)mt9v03x_image[row][col] * 9U;
            } else {
                // 取 3×3 共 9 个像素的和
                sum  = mt9v03x_image[row-1][col-1];    // 左上
                sum += mt9v03x_image[row-1][col];      // 正上
                sum += mt9v03x_image[row-1][col+1];    // 右上
                sum += mt9v03x_image[row][col-1];      // 左
                sum += mt9v03x_image[row][col];        // 自己
                sum += mt9v03x_image[row][col+1];      // 右
                sum += mt9v03x_image[row+1][col-1];    // 左下
                sum += mt9v03x_image[row+1][col];      // 正下
                sum += mt9v03x_image[row+1][col+1];    // 右下
                // 9 个像素的平均值就是去噪后的值
            }
            uint8 v = (uint8)(sum / 9);      // 除 9 得到平均值
            g_processed_image[row][col] = v; // OLED 与控制算法读取同一份滤波图
            hist[v]++;                       // 统计每个灰度值出现了几次（建直方图）
        }
    }

    // ─────────── 第二步：大津法（Otsu）找最佳阈值 ───────────
    /*
     * 直方图是一根根柱子，每根柱子的位置 = 灰度值（0~255），高度 = 有多少像素是这个灰度
     *
     * 想象一下赛道图像：
     *   - 白色赛道区域 → 灰度值很大（靠近 255）
     *   - 深色背景区域 → 灰度值很小（靠近 0）
     * 直方图上就会有两座"山"：一座低灰度山，一座高灰度山
     *
     * 大津法要干的事：在 0~255 之间找一个"最佳阈值"，
     * 让两座山"分开得最彻底"。
     * 数学上说就是让"类间方差"最大。
     */
    uint32 total = (uint32)MC_IMAGE_W * MC_IMAGE_H;   // 总像素数 188×70

    // 先算所有像素的灰度总和
    uint32 sum_all = 0;
    for (uint16 t = 0; t < 256; t++) sum_all += t * hist[t];

    uint32 w0 = 0, sum0 = 0;     // w0 = 背景的像素数(累计), sum0 = 背景的灰度总和
    float  best_var = 0.0f;       // 记录找到的最大方差
    uint8  threshold = 128;       // 最终选出的阈值，默认 128

    // 从灰度值 0 试到 255，看哪个值当阈值效果最好
    for (uint16 t = 0; t < 256; t++) {
        w0 += hist[t];            // 把灰度值 <= t 的像素都算作"背景"
        if (w0 == 0) continue;    // 还没有背景像素，跳过
        sum0 += t * hist[t];      // 累加背景的灰度总和

        uint32 w1 = total - w0;    // 剩下的像素 = 前景(白色赛道)
        if (w1 == 0) break;       // 没有前景像素了，后面的不用试了

        float m0 = (float)sum0 / w0;                     // 背景的平均灰度
        float m1 = (float)(sum_all - sum0) / w1;         // 前景的平均灰度
        float var = (float)w0 * (float)w1 * (m0 - m1) * (m0 - m1);  // 类间方差

        // 方差越大 → 两部分分得越开 → 这阈值越好
        if (var > best_var) {
            best_var = var;
            threshold = (uint8)t;  // 记下当前这个最好的阈值
        }
    }
    // 执行到这里，threshold 就是大津法算出的"最适合"的阈值
    g_otsu_threshold = threshold;
    int16 mid = MC_IMAGE_W / 2;    // 图像中间列 = 188/2 = 94

    // ─────────── 最长白列搜线法 ───────────
    /*
     * 第一步：每列从顶部（row0，离车最近）向下（向远处）数连续白点
     * 第二步：找左右最长白列（确定赛道在底部的左右范围）
     * 第三步：逐行用"白→黑跳变"在最长白列范围内找边界
     * 中线 = (左 + 右) / 2
     */
    int16 col_white_count[MC_IMAGE_W];
    for (col = 0; col < MC_IMAGE_W; col++) {
        int16 cnt = 0;
        for (row = 0; row < MC_IMAGE_H; row++) {
            if (g_processed_image[row][col] > threshold) cnt++;
            else break;
        }
        col_white_count[col] = cnt;
    }

    // 左最长白列：左→右扫描，取连续白点数最多的列（最左的赛道列）
    int16 left_max_col = mid;
    g_left_max_white_count = 0;
    for (col = 0; col < MC_IMAGE_W; col++) {
        if (col_white_count[col] > g_left_max_white_count) {
            g_left_max_white_count = col_white_count[col];
            left_max_col = col;
        }
    }

    // 右最长白列：右→左扫描，取连续白点数最多的列（最右的赛道列）
    int16 right_max_col = mid;
    g_right_max_white_count = 0;
    for (col = MC_IMAGE_W - 1; col >= 0; col--) {
        if (col_white_count[col] > g_right_max_white_count) {
            g_right_max_white_count = col_white_count[col];
            right_max_col = col;
        }
    }

    // 长度 L 是从顶部（row0）向下（往远处）的连续白点数，因此有效行终点为 L。
    // 终点更远的行已经被黑色截断，不能再扫描更远可能出现的高处白块。
    int16 left_valid_end = g_left_max_white_count;
    int16 right_valid_end = g_right_max_white_count;

    // 逐行找左右边界（row=0 最近 → row=MC_IMAGE_H-1 最远）
    int16 valid_count = 0;
    for (row = 0; row < MC_IMAGE_H; row++)
    {
        int16 left = 0, right = MC_IMAGE_W - 1;
        uint8 found_left = 0, found_right = 0;
        uint8 boundary_left = 0, boundary_right = 0;

        // 左侧只在左最长白列连续覆盖的行内搜线，避免越过黑区扫描远处白块。
        if (row < left_valid_end) {
            for (col = left_max_col; col >= 1; col--) {
                if (g_processed_image[row][col] > threshold
                    && g_processed_image[row][col - 1] <= threshold) {
                    left = col;
                    found_left = 1;
                    boundary_left = 1;
                    break;
                }
            }
        }
        // 向左没有找到真实跳变时，左边界保持屏幕左侧 0；仍记为丢线。
        if (!found_left) {
            left = 0;
            found_left = 1;
        }

        // 右侧同理，使用右最长白列自己的有效范围。
        if (row < right_valid_end) {
            for (col = right_max_col; col < MC_IMAGE_W - 1; col++) {
                if (g_processed_image[row][col] > threshold
                    && g_processed_image[row][col + 1] <= threshold) {
                    right = col;
                    found_right = 1;
                    boundary_right = 1;
                    break;
                }
            }
        }
        // 向右没有找到真实跳变时，右边界保持屏幕右侧；仍记为丢线。
        if (!found_right) {
            right = MC_IMAGE_W - 1;
            found_right = 1;
        }

        if (found_left && found_right && right > left) {
            // ── 左右边界都通过真实白→黑跳变找到，且右 > 左 ──
            // 直接用边界计算当前行的中线
            g_left_edge[row]  = left;
            g_right_edge[row] = right;
            g_center_line[row] = (left + right) / 2;
        } else if (row > 0) {
            // ── 该行没找到靠谱边界，继承上一行（更靠近车）的数据 ──
            g_left_edge[row]  = g_left_edge[row - 1];
            g_right_edge[row] = g_right_edge[row - 1];
            g_center_line[row] = g_center_line[row - 1];
        } else {
            // ── 第 0 行（最近处）也没找到边界 ──
            // 无上一行可继承，直接回到图像中心
            g_left_edge[row]  = mid;
            g_right_edge[row] = mid;
            g_center_line[row] = mid;
        }
        // 记录此行是否用真实跳变找到的（供后续十字补线、丢线判定使用）
        g_boundary_left[row] = boundary_left;
        g_boundary_right[row] = boundary_right;
        // 只有左右两侧都由真实白→黑跳变找到，才算一行有效边界。
        if (boundary_left && boundary_right) valid_count++;
    }

    // ─────────── 场景优化：十字路口检测与补线 ───────────
    // 暂时关闭十字补线：保留 Scene_optimization_algorithm 模块，后续需要时取消注释即可。
    // Scene_FindCrossTurnPoint();
    // Scene_CrossLineRepair();

    // ── 判断是否冲出赛道 ──
    // 取 row[0] ~ row[g_out_track_rows-1] 所有像素的总平均值。
    // 平均值 < 阈值 → 画面过暗 → 判定冲出赛道。
    {
        uint32 total_pixels = (uint32)g_out_track_rows * MC_IMAGE_W;
        uint32 sum = 0;
        for (row = 0; row < g_out_track_rows; row++) {
            for (col = 0; col < MC_IMAGE_W; col++) {
                sum += g_processed_image[row][col];
            }
        }
        uint8 avg = (uint8)(sum / total_pixels);
        g_near_avg = avg;
        g_line_valid = (avg >= g_track_threshold);
    }
    if (!g_line_valid) return;    // 冲出赛道了就不算偏差了，直接返回

    // ─────────── 第四步：算偏差（单行）───────────
    /*
     * 偏差 = 图像正中间（列 94） 减去  顶部第 g_near_rows 行的中线列号
     * 只取离小车最近的那一行，不做平均。
     *
     * 比如：顶部第 35 行的中线在列 100，说明车道偏右
     *       偏差 = 94 - 100 = -6（负值 = 车偏右）
     */
    int16 dev_row = g_near_rows - 1;
    if (dev_row < 0) dev_row = 0;
    if (dev_row < MC_IMAGE_H) {
        g_raw_deviation = (int16)(MC_IMAGE_W / 2 - g_center_line[dev_row]);
    }

    // ─────────── 第五步：一阶低通滤波 ───────────
    /*
     * 作用：让偏差变化平滑，不要一帧跳很大
     * 新偏差 = 0.5 × 旧偏差 + 0.5 × 新算出的偏差
     * 滤波响应比原来的 0.7/0.3 更快，减少弯道中的滞后感。
     */
    g_deviation = (int16)(g_deviation * 0.5f + g_raw_deviation * 0.5f);
}

// ==================== IMU ====================

static void mc_imu_read(void) {
    if (!imu_init_ok) return;

    imu660ra_get_gyro();
    imu660ra_get_acc();
    imu660_data.acc_x  = imu660ra_acc_transition(imu660ra_acc_x);
    imu660_data.acc_y  = imu660ra_acc_transition(imu660ra_acc_y);
    imu660_data.acc_z  = imu660ra_acc_transition(imu660ra_acc_z);
    imu660_data.gyro_x = imu660ra_gyro_transition(imu660ra_gyro_x);
    imu660_data.gyro_y = imu660ra_gyro_transition(imu660ra_gyro_y);
    imu660_data.gyro_z = imu660ra_gyro_transition(imu660ra_gyro_z);

    imu660_calculate(0.01f);
    g_roll  = imu660_data.roll;
    g_pitch = imu660_data.pitch;
    g_yaw   = imu660_data.yaw;
    // 陀螺仪低通滤波，抑制高频噪声
    g_gyro_z = MC_GYRO_LPF_ALPHA * imu660_data.gyro_z + (1.0f - MC_GYRO_LPF_ALPHA) * g_gyro_z;
}


static void mc_steering_control(void) {
    int16 base_speed = g_cruise_speed;
    float steer;
    int16 left, right;
    int16 eff_dev = (g_steer_test_mode) ? g_steer_test_dev : g_deviation;

    // 坡道速度补偿
    if      (g_pitch > MC_PITCH_THRESH_UP)   base_speed += MC_PITCH_COMP_UP;
    else if (g_pitch < MC_PITCH_THRESH_DOWN) base_speed -= MC_PITCH_COMP_DOWN;

    // 丢线完全停车（测试模式跳过丢线判定），同时锁住巡线
    if (!g_steer_test_mode && !g_line_valid) {
        g_auto_run_locked = 1;
        g_auto_run_mode = 0;
        g_motor_left = 0;
        g_motor_right = 0;
        motor_stop_all();
        return;
    }

    base_speed = clamp_i16(base_speed, 0, 35);

    // 转向死区：偏差绝对值 < 死区阈值时不转向，避免直道微抖
    {
        int16 abs_dev = eff_dev; if (abs_dev < 0) abs_dev = -abs_dev;
        if (abs_dev < g_steer_deadzone) eff_dev = 0;
    }

    // 曲率放大转向：row30 vs row60 中线差值 > 阈值则视为弯道，放大转向力度
    // TODO: 阈值和增益后续可改为 OLED 可调参数
    {
        int16 near_mid = g_center_line[MC_CURVE_NEAR_ROW];
        int16 far_mid  = g_center_line[MC_CURVE_FAR_ROW];
        int16 curve_degree = near_mid - far_mid;
        if (curve_degree < 0) curve_degree = -curve_degree;
        g_curve_degree = curve_degree;                  // 保存给 OLED 显示

        float curve_gain_val = 1.0f;                          // 直道：无增益
        if (curve_degree > MC_CURVE_THRESH)               // 弯道：放大转向
            curve_gain_val = g_curve_gain;

        // 转向 = 曲率增益 × P × 偏差 - D × 陀螺仪
        steer = curve_gain_val * g_k_steer * (float)eff_dev - MC_K_DAMP * g_gyro_z;
    }
    if (steer >  MC_MAX_STEER) steer =  MC_MAX_STEER;
    if (steer < -MC_MAX_STEER) steer = -MC_MAX_STEER;

    // 差速输出：偏差>0 steer>0 → left快/right慢 → 右转修正
    left  = (int16)((float)base_speed + steer);
    right = (int16)((float)base_speed - steer);

    // 弯道降速：左右等比例缩，差速比例不变
    if (g_curve_degree > MC_CURVE_THRESH) {
        left  = (int16)((float)left  * g_curve_speed_coef);
        right = (int16)((float)right * g_curve_speed_coef);
    }

    // 等比限幅
    int16 peak = left > 0 ? left : -left;
    if (right > peak) peak = right;
    if (-right > peak) peak = -right;
    if (peak > MC_MOTOR_LIMIT) { left = (int16)((int32)left * MC_MOTOR_LIMIT / peak); right = (int16)((int32)right * MC_MOTOR_LIMIT / peak); }

    left  = clamp_i16(left,  -MC_MOTOR_LIMIT, MC_MOTOR_LIMIT);
    right = clamp_i16(right, -MC_MOTOR_LIMIT, MC_MOTOR_LIMIT);

    g_motor_left  = left;
    g_motor_right = right;
    if (!g_motor_output_disabled) {
        motor_set_speed(MOTOR_1, left);
        motor_set_speed(MOTOR_2, right);
    }
}

// ==================== 公开接口 ====================

void MotionControl_Init(void) {
    motor_init();
    mt9v03x_init();
    imu_init_ok = (imu660ra_init() == 0);

    g_deviation     = 0;
    g_raw_deviation = 0;
    g_line_valid    = 0;
    g_roll = g_pitch = g_yaw = 0.0f;
    g_gyro_z = 0.0f;
    g_motor_left = g_motor_right = 0;
    g_motor_test_mode = 0;
    g_camera_preview_mode = 0;
    g_steer_test_mode = 0;
    g_steer_test_dev  = 0;

    for (int16 i = 0; i < MC_IMAGE_H; i++) {
        g_left_edge[i]  = MC_IMAGE_W / 2;
        g_right_edge[i] = MC_IMAGE_W / 2;
        g_center_line[i] = MC_IMAGE_W / 2;
    }
}

void MotionControl_ProcessFrame(void) {
    // 测试模式不处理图像，避免巡线状态改变电机测试结果。
    if (g_motor_test_mode || g_steer_test_mode) return;

    if (mt9v03x_finish_flag) {
        mt9v03x_finish_flag = 0;
        DVP->CR0 &= ~0x01;
        mc_image_process();
        DVP->CR0 |= 0x01;
    }
}

void MotionControl_ControlTick(void) {
    // 电机测试、图像预览或自动巡线关闭时屏蔽转向环和电机输出
    if (g_motor_test_mode || g_camera_preview_mode || !g_auto_run_mode) return;

    // 超时倒计时（每 tick = 10ms，静默模式不计时）
    if (g_auto_run_ticks_left > 0 && !g_motor_output_disabled) {
        g_auto_run_ticks_left--;
        if (g_auto_run_ticks_left == 0) {
            g_auto_run_locked = 1;
            g_auto_run_mode = 0;
            MotionControl_Stop();
            return;
        }
    }

    mc_imu_read();
    mc_steering_control();
}

void MotionControl_Update(void) {
    MotionControl_ControlTick();
}

void MotionControl_Stop(void) {
    g_motor_left = g_motor_right = 0;
    motor_stop_all();
}

void MotionControl_EnterMotorTest(void) {
    g_motor_test_mode = 1;
    MotionControl_Stop();
}

void MotionControl_SetMotorTest(int16 left_speed, int16 right_speed) {
    if (!g_motor_test_mode) return;

    g_motor_left = clamp_i16(left_speed, -100, 100);
    g_motor_right = clamp_i16(right_speed, -100, 100);
    motor_set_speed(MOTOR_1, g_motor_left);
    motor_set_speed(MOTOR_2, g_motor_right);
}

void MotionControl_ExitMotorTest(void) {
    MotionControl_Stop();
    g_motor_test_mode = 0;
}

void MotionControl_EnterCameraPreview(void) {
    g_camera_preview_mode = 1;
    MotionControl_Stop();
}

void MotionControl_ExitCameraPreview(void) {
    MotionControl_Stop();
    g_camera_preview_mode = 0;
}

void MotionControl_EnterAutoRun(void) {
    g_auto_run_mode = 1;
    g_auto_run_locked = 0;
    g_auto_run_ticks_left = g_auto_run_timeout * 100;  // 秒 → 10ms 滴答数
}

void MotionControl_ExitAutoRun(void) {
    g_auto_run_mode = 0;
    MotionControl_Stop();
}

uint8 MotionControl_IsAutoRunLocked(void) {
    return g_auto_run_locked;
}

void MotionControl_ClearAutoRunLock(void) {
    g_auto_run_locked = 0;
}

void MotionControl_DisableMotorOutput(void) {
    g_motor_output_disabled = 1;
}

void MotionControl_EnableMotorOutput(void) {
    g_motor_output_disabled = 0;
}

void MotionControl_SetAutoRunTimeout(int16 sec) {
    sec = clamp_i16(sec, 1, 120);
    g_mc_auto_run_timeout = sec;
    g_auto_run_timeout = sec;
}
void MotionControl_SetCurveSpeedCoef(float coef) {
    if (coef < 0.3f) coef = 0.3f;
    if (coef > 1.0f) coef = 1.0f;
    g_mc_curve_speed_coef = coef;
    g_curve_speed_coef = coef;
}

void MotionControl_EnterSteerTest(void) {
    MotionControl_Stop();
    // 暂停 DVP 采集，避免测试期间积累旧帧
    DVP->CR0 &= ~0x01;
    mt9v03x_finish_flag = 0;
    g_steer_test_mode  = 1;
    g_steer_test_dev   = 0;
}

void MotionControl_SetSteerTestDev(int16 dev) {
    if (!g_steer_test_mode) return;
    g_steer_test_dev = dev;
}

void MotionControl_ExitSteerTest(void) {
    MotionControl_Stop();
    g_steer_test_mode = 0;
    g_steer_test_dev  = 0;
    // 重新初始化摄像头，恢复到正常巡线状态
    mt9v03x_init();
}

const uint8 *MotionControl_GetProcessedImage(void) {
    return &g_processed_image[0][0];
}

uint8 MotionControl_GetOtsuThreshold(void) {
    return g_otsu_threshold;
}

int16 MotionControl_GetDeviation(void) {
    return g_deviation;
}

int16 MotionControl_GetTestDeviation(void) {
    return g_steer_test_dev;
}

void MotionControl_GetIMUAngles(float *roll, float *pitch, float *yaw) {
    if (roll)  *roll  = g_roll;
    if (pitch) *pitch = g_pitch;
    if (yaw)   *yaw   = g_yaw;
}

float MotionControl_GetGyroZ(void) {
    return g_gyro_z;
}
int16 MotionControl_GetCurveDegree(void) {
    return g_curve_degree;
}

uint8 MotionControl_GetLineValid(void) {
    return g_line_valid;
}

uint8 MotionControl_GetNearAvg(void) {
    return g_near_avg;
}

void MotionControl_GetMotorOutput(int16 *left, int16 *right) {
    if (left)  *left  = g_motor_left;
    if (right) *right = g_motor_right;
}

// ==================== 调参接口 ====================

void MotionControl_SetCruiseSpeed(int16 speed) {
    speed = clamp_i16(speed, 0, 100);
    g_mc_cruise_speed = speed;
    g_cruise_speed = speed;
}
void MotionControl_SetKSteer(float k) {
    if (k < 0.01f) k = 0.01f;
    if (k > 2.0f)  k = 2.0f;
    g_mc_k_steer = k;
    g_k_steer = k;
}
void MotionControl_SetCurveGain(float gain) {
    if (gain < 0.5f)  gain = 0.5f;
    if (gain > 5.0f)  gain = 5.0f;
    g_mc_curve_gain = gain;
    g_curve_gain = gain;
}
void MotionControl_SetTrackThreshold(uint8 thresh) {
    g_mc_track_threshold = thresh;
    g_track_threshold = thresh;
}
void MotionControl_SetOutTrackRows(int16 rows) {
    rows = clamp_i16(rows, 1, MC_IMAGE_H);
    g_mc_out_track_rows = rows;
    g_out_track_rows = rows;
}
void MotionControl_SetSteerDeadZone(int16 dz) {
    dz = clamp_i16(dz, 0, 20);
    g_mc_steer_deadzone = dz;
    g_steer_deadzone = dz;
}
void MotionControl_ApplyParams(void) {
    MotionControl_SetCruiseSpeed(g_mc_cruise_speed);
    MotionControl_SetKSteer(g_mc_k_steer);
    MotionControl_SetCurveGain(g_mc_curve_gain);
    MotionControl_SetOutTrackRows(g_mc_out_track_rows);
    MotionControl_SetTrackThreshold(g_mc_track_threshold);
    MotionControl_SetSteerDeadZone(g_mc_steer_deadzone);
    MotionControl_SetAutoRunTimeout(g_mc_auto_run_timeout);
    MotionControl_SetCurveSpeedCoef(g_mc_curve_speed_coef);
}
