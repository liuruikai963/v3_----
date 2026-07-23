/*
 * Scene_optimization_algorithm.c
 *
 * 场景优化算法模块
 *   三段式架构：拐点检测 → 十字条件判定 → 最小二乘拟合补线
 *
 *   1. FindCrossTurnPoint() : 差分法遍历图像各行，识别赛道边线突变拐点
 *   2. CrossLineRepair()    : 丢线行数 + 成对拐点 + 弯道标志 → 判定十字/弯道/直道
 *   3. run() + advanced_regression() : 最小二乘拟合直线 x=B*y+A，覆盖丢失边界
 *
 * 拐点定义：
 *   lefty[0]  = 左下拐点y（近处，左边界向右突变）
 *   lefty[1]  = 左上拐点y（远处，左边界向左突变）
 *   righty[0] = 右下拐点y（近处，右边界向左突变）
 *   righty[1] = 右上拐点y（远处，右边界向右突变）
 */

#include "Scene_optimization_algorithm.h"
#include "Motion Control.h"        // MC_IMAGE_W/H, g_left_edge, g_right_edge, ...
#include "zf_common_headfile.h"    // printf, uint8, int16

// ==================== 全局变量 ====================

static int16 lefty[2] = {0, 0};    // [0]=左下拐点y  [1]=左上拐点y
static int16 righty[2] = {0, 0};   // [0]=右下拐点y  [1]=右上拐点y

static uint8 l_down_flag = 0;      // 找到左下拐点
static uint8 r_down_flag = 0;      // 找到右下拐点
static uint8 l_up_flag = 0;        // 找到左上拐点
static uint8 r_up_flag = 0;        // 找到右上拐点

static float parameterB = 0.0f;    // 拟合直线斜率  x = B*y + A
static float parameterA = 0.0f;    // 拟合直线截距

static uint8 sc_guai = 0;          // 弯道标志：1=弯道，禁止十字补线
static uint8 sc_a = 0;             // 左右边线同时连续丢线行数
static uint8 sc_abu = 0;           // 二次扫线辅助触发标志
static uint8 flagl = 0;            // 左边界拟合完成标志
static uint8 flagr = 0;            // 右边界拟合完成标志

// ==================== 工具函数 ====================

static int16 sc_abs(int16 v) {
    return v < 0 ? -v : v;
}

// ==================== 最小二乘拟合 ====================

/*
 * advanced_regression —— 四点最小二乘拟合直线 x = B*y + A
 *
 * type = 1 : 用 g_left_edge[y1~y4] 拟合左边界直线
 * type = 2 : 用 g_right_edge[y1~y4] 拟合右边界直线
 *
 * 采样点：左下拐点前2行、左下拐点、左上拐点、左上拐点后2行（或对应的右侧）
 * 结果写入全局变量 parameterB（斜率）和 parameterA（截距）
 */
static void advanced_regression(int type, int16 y1, int16 y2, int16 y3, int16 y4)
{
    float x1, x2, x3, x4;
    float sy, sx, syy, syx, d;

    // 取出四个采样点的边界坐标
    if (type == 1) {
        x1 = (float)g_left_edge[y1];  x2 = (float)g_left_edge[y2];
        x3 = (float)g_left_edge[y3];  x4 = (float)g_left_edge[y4];
    } else {  // type == 2
        x1 = (float)g_right_edge[y1]; x2 = (float)g_right_edge[y2];
        x3 = (float)g_right_edge[y3]; x4 = (float)g_right_edge[y4];
    }

    // 最小二乘法：n=4 给拟合 x = B*y + A
    // 统计量: Σx, Σy, Σy², Σyx
    sy  = (float)(y1 + y2 + y3 + y4);
    sx  = x1 + x2 + x3 + x4;
    syy = (float)(y1*y1 + y2*y2 + y3*y3 + y4*y4);
    syx = (float)(y1)*x1 + (float)(y2)*x2 + (float)(y3)*x3 + (float)(y4)*x4;

    d = 4.0f * syy - sy * sy;   // 分母 = n·Σy² - (Σy)²
    if (d > 0.01f) {
        // 斜率 B = (n·Σyx - Σy·Σx) / d
        parameterB = (4.0f * syx - sy * sx) / d;
        // 截距 A = (Σx - B·Σy) / n
        parameterA = (sx - parameterB * sy) / 4.0f;
    } else {
        parameterB = 0.0f;
        parameterA = 0.0f;
    }
}

// ==================== 补线执行 ====================

/*
 * run —— 用拟合好的直线覆盖边界数组
 *
 * type = 1 : 补左边界 g_left_edge[ startline .. endline )
 * type = 2 : 补右边界 g_right_edge[]
 * type = 0 : 补中线 g_center_line[] = (g_left_edge + g_right_edge) / 2
 *
 * 参数 b, a 来自 advanced_regression 的结果，直线模型 x = b*y + a
 * 超出范围时：左边界设 max_col（丢线标记），右边界设 0（丢线标记）
 */
static void run(int type, int16 startline, int16 endline, float b, float a)
{
    int16 i, max_col = MC_IMAGE_W - 1;

    for (i = startline; i < endline; i++) {
        int16 val;
        if (type == 0) {
            // 中线性 = (左 + 右) / 2，钳位到 [0, max_col]
            val = (int16)((g_left_edge[i] + g_right_edge[i]) / 2);
            if (val < 0) val = 0;
            else if (val > max_col) val = max_col;
            g_center_line[i] = val;
            continue;
        }

        // 用直线 x = b*y + a 计算每行的边界坐标
        val = (int16)(b * (float)i + a);

        if (type == 1) {
            // 左边界补线：越界 → 丢线标记(max_col)
            if (val < 0 || val > max_col) val = max_col;
            g_left_edge[i] = val;
        } else {  // type == 2
            // 右边界补线：越界 → 丢线标记(0)
            if (val < 0 || val > max_col) val = 0;
            g_right_edge[i] = val;
        }
    }
}

// ==================== 第一步：拐点检测 ====================

/*
 * Scene_FindCrossTurnPoint —— 差分法检测四个拐点
 *
 * y坐标约定：y 越大 = 图像下方（近处），y 越小 = 图像上方（远处）
 *
 * 检测原理：
 *   相邻行边界坐标的跳变 > 3 像素 + 前后稳定 → 判定为拐点
 *
 * 左下拐点（近处，边界向右突变）：
 *   连续两行稳定 → i+2行左边界突然右移 >3 → 赛道变窄 → 拐点在 i+1
 *
 * 右下拐点（近处，边界向左突变）：
 *   连续两行稳定 → i+2行右边界突然左移 <-3 → 赛道变窄 → 拐点在 i+1
 *
 * 左上拐点（远处，边界向左突变）：
 *   第i行左边界突然左移 <-3 → 之后两行稳定 → 赛道变宽 → 拐点在 i
 *
 * 右上拐点（远处，边界向右突变）：
 *   第i行右边界突然右移 >3 → 之后两行稳定 → 赛道变宽 → 拐点在 i
 */
void Scene_FindCrossTurnPoint(void)
{
    int16 i, H = MC_IMAGE_H, W = MC_IMAGE_W;

    // 复位所有拐点标志和坐标
    l_down_flag = 0; r_down_flag = 0;
    l_up_flag   = 0; r_up_flag   = 0;
    lefty[0] = 0;  lefty[1] = 0;
    righty[0] = 0; righty[1] = 0;

    // =================== 左下拐点 ===================
    // 前提：行0/1/3的左边界都正常找到（不丢线）
    if (g_boundary_left[0] && g_boundary_left[1] && g_boundary_left[3]) {
        for (i = 1; i < H - 2; i++) {
            if (sc_abs(g_left_edge[i] - g_left_edge[i - 1]) < 5       // i-1与i稳定
             && sc_abs(g_left_edge[i + 1] - g_left_edge[i]) < 5       // i与i+1稳定
             && (g_left_edge[i + 2] - g_left_edge[i + 1]) > 3         // ← 向右突变！
             && g_left_edge[i + 1] < W - 8                            // 不在极右边
             && i + 1 < H * 2 / 3)                                    // 近处（下方2/3）
            {
                lefty[0] = (int16)(i + 1);         // 拐点在 i+1 行
                printf("[Scene] 左下拐点 y=%d x=%d\r\n",
                       lefty[0], g_left_edge[i + 1]);
                l_down_flag = 1;
                break;
            }
        }
    }

    // =================== 右下拐点 ===================
    if (g_boundary_right[0] && g_boundary_right[1] && g_boundary_right[3]) {
        for (i = 1; i < H - 2; i++) {
            if (sc_abs(g_right_edge[i] - g_right_edge[i - 1]) < 5
             && sc_abs(g_right_edge[i + 1] - g_right_edge[i]) < 5
             && (g_right_edge[i + 2] - g_right_edge[i + 1]) < -3      // ← 向左突变！
             && g_right_edge[i + 1] > 2                               // 不在极左边
             && i + 1 < H * 2 / 3)
            {
                righty[0] = (int16)(i + 1);
                printf("[Scene] 右下拐点 y=%d x=%d\r\n",
                       righty[0], g_right_edge[i + 1]);
                r_down_flag = 1;
                break;
            }
        }
    }

    // =================== 左上拐点 ===================
    for (i = 1; i < H - 2; i++) {
        if ((g_left_edge[i] - g_left_edge[i - 1]) < -3                 // ← 向左突变！
         && sc_abs(g_left_edge[i + 1] - g_left_edge[i]) < 4           // 之后稳定
         && sc_abs(g_left_edge[i + 2] - g_left_edge[i + 1]) < 4
         && g_left_edge[i] < W - 7                                    // 不在极右边
         && i > lefty[0])                                              // 在左下拐点之后（更远处）
        {
            lefty[1] = (int16)i;                      // 拐点在第 i 行
            printf("[Scene] 左上拐点 y=%d x=%d\r\n",
                   lefty[1], g_left_edge[i]);
            l_up_flag = 1;
            break;
        }
    }

    // =================== 右上拐点 ===================
    for (i = 1; i < H - 2; i++) {
        if ((g_right_edge[i] - g_right_edge[i - 1]) > 3                // ← 向右突变！
         && sc_abs(g_right_edge[i + 1] - g_right_edge[i]) < 4
         && sc_abs(g_right_edge[i + 2] - g_right_edge[i + 1]) < 4
         && g_right_edge[i] > 2                                       // 不在极左边
         && i > righty[0])                                             // 在右下拐点之后
        {
            righty[1] = (int16)i;
            printf("[Scene] 右上拐点 y=%d x=%d\r\n",
                   righty[1], g_right_edge[i]);
            r_up_flag = 1;
            break;
        }
    }
}

// ==================== 第二步：十字补线 ====================

/*
 * Scene_CrossLineRepair —— 触发十字补线 + 拟合 + 补线
 *
 * 触发条件：
 *   1. 丢线行数 sc_a >= 4 && (左成对拐点 || 右成对拐点) → 正入十字
 *   2. 二次扫线 sc_abu >= 3 → 强制补线
 *
 * 弯道保护：sc_guai == 1 时完全禁止补线，避免弯道误判
 *
 * 补线流程：
 *   - 左边界拟合：左下拐点 + 左上拐点 + 附近采样点 → 拟合 → 覆盖丢失区域
 *   - 右边界拟合：同理
 *   - 中线补线：用拟合后的左右边界求中 = (L + R) / 2
 */
void Scene_CrossLineRepair(void)
{
    int16 i;
    uint8 in_lost = 0;
    uint8 trigger;

    flagl = 0; flagr = 0; sc_a = 0;

    // ── 计算最大连续丢线行数 sc_a ──
    // 丢线定义：左边界和右边界都未通过跳变找到
    for (i = 0; i < MC_IMAGE_H; i++) {
        if (!g_boundary_left[i] && !g_boundary_right[i]) {
            if (!in_lost) { in_lost = 1; sc_a = 1; }
            else sc_a++;
        } else {
            in_lost = 0;
        }
    }

    // ── 触发条件判定 ──
    trigger = ((sc_a >= 4 && ((lefty[0] > 0 && lefty[1] > 0)
                           || (righty[0] > 0 && righty[1] > 0)))
            || sc_abu >= 3);

    if (!trigger) return;  // 不满足条件 → 不补线

    // ========== 左边界拟合与补线 ==========
    if (lefty[0] >= 2 && lefty[1] >= 2 && !sc_guai) {
        // 采样4点拟合左边界直线：左下拐点前2行、左下拐点、左上拐点、左上拐点后2行
        advanced_regression(1, lefty[0] - 2, lefty[0], lefty[1], lefty[1] + 2);
        printf("[Scene] 左斜率 B=%.2f  截距 A=%.2f\r\n", parameterB, parameterA);
        run(1, lefty[0], lefty[1], parameterB, parameterA);
        flagl = 1;
    }

    // ========== 右边界拟合与补线 ==========
    if (righty[0] >= 2 && righty[1] >= 2 && !sc_guai) {
        advanced_regression(2, righty[0] - 2, righty[0], righty[1], righty[1] + 2);
        printf("[Scene] 右斜率 B=%.2f  截距 A=%.2f\r\n", parameterB, parameterA);
        run(2, righty[0], righty[1], parameterB, parameterA);
        flagr = 1;
    }

    // ========== 中线补线（入十字前拉线） ==========
    if ((r_down_flag || l_down_flag) && !sc_guai) {
        if (flagl && !flagr) {
            // 只补了左边界 → 用左边界拟合的中线延伸
            run(0, lefty[0], lefty[1], parameterB, parameterA);
            printf("[Scene] 入十字前拉线(左) a=%d\r\n", sc_a);
            // 二次扫线时延伸到图像顶部和底部
            if (sc_abu >= 3) {
                run(0, 0, lefty[0], parameterB, parameterA);
                run(0, lefty[1], MC_IMAGE_H / 2 + 10, parameterB, parameterA);
            }
        } else {
            // 有右边界 → 用右边界拟合的中线延伸
            run(0, righty[0], righty[1], parameterB, parameterA);
            printf("[Scene] 入十字前拉线(右) a=%d\r\n", sc_a);
            if (sc_abu >= 3) {
                run(0, 0, righty[0], parameterB, parameterA);
                run(0, righty[1], MC_IMAGE_H / 2 + 10, parameterB, parameterA);
            }
        }
    }
}

// ==================== 弯道模式设置 ====================

void Scene_SetCurveMode(uint8 is_curve) {
    sc_guai = is_curve;
}
