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

/**
 * find_missing_pair —— 从真实边界标志中寻找最长连续缺口
 *
 * 图像坐标：row=0 在顶部（远处），row=H-1 在底部（近处）。
 * 缺口前一行是上拐点，缺口后一行是下拐点，因此 upper < lower。
 */
static uint8 find_missing_pair(const uint8 *valid, int16 valid_start,
                               int16 *upper, int16 *lower)
{
    // 最长白列长度 L 对应有效行 [H-L, H-1]；跳过它上方的黑色无效区域。
    int16 row = valid_start + 1;
    int16 best_len = 0;
    *upper = 0;
    *lower = 0;

    while (row < MC_IMAGE_H - 1) {
        int16 start;
        int16 len;
        if (valid[row]) {
            row++;
            continue;
        }
        start = row;
        while (row < MC_IMAGE_H && !valid[row]) row++;
        len = row - start;
        if (start > 0 && row < MC_IMAGE_H && len >= 4 && len > best_len) {
            best_len = len;
            *upper = start - 1;
            *lower = row;
        }
    }
    return best_len >= 4;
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

/**
 * repair_cross_center —— 用十字下方的真实车道中点拟合直行中线
 *
 * 左右边界分别拟合时，两侧拐点高度可能不同。若直接逐行求平均，尚未补到的
 * 单侧支路会把中线拉斜。因此中线独立使用近处真实边界拟合，保持车辆直行。
 */
static uint8 repair_cross_center(int16 startline, int16 endline)
{
    int16 row;
    int16 n = 0;
    float sy = 0.0f, sx = 0.0f, syy = 0.0f, syx = 0.0f;
    float d, b, a;

    for (row = endline; row < MC_IMAGE_H; row++) {
        if (g_boundary_left[row] && g_boundary_right[row]
         && g_right_edge[row] - g_left_edge[row] < MC_IMAGE_W * 3 / 4) {
            float y = (float)row;
            float x = (float)(g_left_edge[row] + g_right_edge[row]) * 0.5f;
            sy += y; sx += x; syy += y * y; syx += y * x;
            n++;
        }
    }
    d = (float)n * syy - sy * sy;
    if (n < 6 || d < 0.01f) return 0;

    b = ((float)n * syx - sy * sx) / d;
    a = (sx - b * sy) / (float)n;
    for (row = startline; row < endline; row++) {
        int16 center = (int16)(b * (float)row + a);
        if (center < 0) center = 0;
        else if (center >= MC_IMAGE_W) center = MC_IMAGE_W - 1;
        g_center_line[row] = center;
    }
    return 1;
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
    int16 left_start = H - g_left_max_white_count;
    int16 right_start = H - g_right_max_white_count;
    int16 left_gap_upper = 0, left_gap_lower = 0;
    int16 right_gap_upper = 0, right_gap_lower = 0;
    uint8 left_gap_found, right_gap_found;

    // 防止异常长度造成数组越界；start 是最长白列在图像中的最上方行号。
    if (left_start < 0) left_start = 0;
    else if (left_start >= H) left_start = H - 1;
    if (right_start < 0) right_start = 0;
    else if (right_start >= H) right_start = H - 1;

    // 复位所有拐点标志和坐标
    l_down_flag = 0; r_down_flag = 0;
    l_up_flag   = 0; r_up_flag   = 0;
    lefty[0] = 0;  lefty[1] = 0;
    righty[0] = 0; righty[1] = 0;

    // 连续缺口只保存为候选端点；先执行下面的差分法，避免缺口端点覆盖真实几何拐点。
    left_gap_found = find_missing_pair(
        g_boundary_left, left_start, &left_gap_upper, &left_gap_lower);
    right_gap_found = find_missing_pair(
        g_boundary_right, right_start, &right_gap_upper, &right_gap_lower);

    // =================== 左下拐点 ===================
    // 前提：图像底部 H-1、H-2、H-4 行的左边界都正常找到（不丢线）。
    if (!l_down_flag && g_boundary_left[MC_IMAGE_H - 1]
        && g_boundary_left[MC_IMAGE_H - 2] && g_boundary_left[MC_IMAGE_H - 4]) {
        // i-1 也必须处于左最长白列覆盖范围，避免在上方黑区找到假拐点。
        for (i = left_start + 1; i < H - 2; i++) {
            if (sc_abs(g_left_edge[i] - g_left_edge[i - 1]) < 5       // i-1与i稳定
             && sc_abs(g_left_edge[i + 1] - g_left_edge[i]) < 5       // i与i+1稳定
             && (g_left_edge[i + 2] - g_left_edge[i + 1]) > 3         // ← 向右突变！
             && g_boundary_left[i + 1]                                // 拐点必须是真实跳变边界，不接受屏幕边缘兜底值
             && g_left_edge[i + 1] < W - 8                            // 不在极右边
             && i + 1 >= H / 3)                                       // 近处（下方2/3）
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
    if (!r_down_flag && g_boundary_right[MC_IMAGE_H - 1]
        && g_boundary_right[MC_IMAGE_H - 2] && g_boundary_right[MC_IMAGE_H - 4]) {
        // 右侧使用自己的最长白列长度，不能与左侧共用固定 H-2 全图范围。
        for (i = right_start + 1; i < H - 2; i++) {
            if (sc_abs(g_right_edge[i] - g_right_edge[i - 1]) < 5
             && sc_abs(g_right_edge[i + 1] - g_right_edge[i]) < 5
             && (g_right_edge[i + 2] - g_right_edge[i + 1]) < -3      // ← 向左突变！
             && g_boundary_right[i + 1]                               // 排除丢线时的屏幕右边缘兜底值
             && g_right_edge[i + 1] > 2                               // 不在极左边
             && i + 1 >= H / 3)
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
    for (i = left_start + 1; !l_up_flag && i < H - 2; i++) {
        if ((g_left_edge[i] - g_left_edge[i - 1]) < -3                 // ← 向左突变！
         && sc_abs(g_left_edge[i + 1] - g_left_edge[i]) < 4           // 之后稳定
         && sc_abs(g_left_edge[i + 2] - g_left_edge[i + 1]) < 4
         && g_boundary_left[i]                                        // 当前拐点必须来自真实边界
         && g_left_edge[i] < W - 7                                    // 不在极右边
         && (!l_down_flag || i < lefty[0]))                             // 上拐点行号必须小于下拐点
        {
            lefty[1] = (int16)i;                      // 拐点在第 i 行
            printf("[Scene] 左上拐点 y=%d x=%d\r\n",
                   lefty[1], g_left_edge[i]);
            l_up_flag = 1;
            break;
        }
    }

    // =================== 右上拐点 ===================
    for (i = right_start + 1; !r_up_flag && i < H - 2; i++) {
        if ((g_right_edge[i] - g_right_edge[i - 1]) > 3                // ← 向右突变！
         && sc_abs(g_right_edge[i + 1] - g_right_edge[i]) < 4
         && sc_abs(g_right_edge[i + 2] - g_right_edge[i + 1]) < 4
         && g_boundary_right[i]                                       // 当前拐点必须来自真实边界
         && g_right_edge[i] > 2                                       // 不在极左边
         && (!r_down_flag || i < righty[0]))                            // 上拐点行号必须小于下拐点
        {
            righty[1] = (int16)i;
            printf("[Scene] 右上拐点 y=%d x=%d\r\n",
                   righty[1], g_right_edge[i]);
            r_up_flag = 1;
            break;
        }
    }

    // 差分法没有找齐时，才用最长连续缺口的上下端点补足缺失拐点。
    if (left_gap_found) {
        if (!l_up_flag) {
            lefty[1] = left_gap_upper;
            l_up_flag = 1;
        }
        if (!l_down_flag) {
            lefty[0] = left_gap_lower;
            l_down_flag = 1;
        }
    }
    if (right_gap_found) {
        if (!r_up_flag) {
            righty[1] = right_gap_upper;
            r_up_flag = 1;
        }
        if (!r_down_flag) {
            righty[0] = right_gap_lower;
            r_down_flag = 1;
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
    uint8 current_lost = 0;
    uint8 trigger;

    flagl = 0; flagr = 0; sc_a = 0;

    // ── 计算最大连续丢线行数 sc_a ──
    // 丢线定义：左边界和右边界都未通过跳变找到
    for (i = 0; i < MC_IMAGE_H; i++) {
        if (!g_boundary_left[i] && !g_boundary_right[i]) {
            current_lost++;
            if (current_lost > sc_a) sc_a = current_lost;
        } else {
            current_lost = 0;
        }
    }

    // ── 触发条件判定 ──
    // 左右上下端点必须属于同一个十字：上端、下端的行号分别接近。
    trigger = ((sc_a >= 4
             && l_down_flag && l_up_flag && r_down_flag && r_up_flag
             && lefty[1] < lefty[0] && righty[1] < righty[0]
             && sc_abs(lefty[1] - righty[1]) <= 16
             && sc_abs(lefty[0] - righty[0]) <= 16)
            || sc_abu >= 3);

    if (!trigger) return;  // 不满足条件 → 不补线

    // ========== 左边界拟合与补线 ==========
    if (lefty[1] >= 2 && lefty[0] <= MC_IMAGE_H - 3 && lefty[1] < lefty[0] && !sc_guai) {
        // 四个点均取自缺口外：上拐点前2行、上拐点、下拐点、下拐点后2行。
        advanced_regression(1, lefty[1] - 2, lefty[1], lefty[0], lefty[0] + 2);
        printf("[Scene] 左斜率 B=%.2f  截距 A=%.2f\r\n", parameterB, parameterA);
        run(1, lefty[1], lefty[0], parameterB, parameterA);
        flagl = 1;
    }

    // ========== 右边界拟合与补线 ==========
    if (righty[1] >= 2 && righty[0] <= MC_IMAGE_H - 3 && righty[1] < righty[0] && !sc_guai) {
        advanced_regression(2, righty[1] - 2, righty[1], righty[0], righty[0] + 2);
        printf("[Scene] 右斜率 B=%.2f  截距 A=%.2f\r\n", parameterB, parameterA);
        run(2, righty[1], righty[0], parameterB, parameterA);
        flagr = 1;
    }

    // ========== 中线补线（入十字前拉线） ==========
    if ((r_down_flag || l_down_flag) && !sc_guai) {
        if (flagl && flagr) {
            // 左右边界都已补好：在两侧缺口并集内使用近处真实车道拟合直行中线。
            int16 start = lefty[1] < righty[1] ? lefty[1] : righty[1];
            int16 end = lefty[0] > righty[0] ? lefty[0] : righty[0];
            if (!repair_cross_center(start, end)) {
                // 近处有效点不足时，退化为使用已补左右边界的平均中线。
                run(0, start, end, 0.0f, 0.0f);
            }
            printf("[Scene] 十字双边补线 a=%d\r\n", sc_a);
        } else if (flagl) {
            // 只补了左边界 → 用左边界拟合的中线延伸
            run(0, lefty[1], lefty[0], parameterB, parameterA);
            printf("[Scene] 入十字前拉线(左) a=%d\r\n", sc_a);
            // 二次扫线时延伸到图像顶部和底部
            if (sc_abu >= 3) {
                run(0, 0, lefty[0], parameterB, parameterA);
                run(0, lefty[1], MC_IMAGE_H / 2 + 10, parameterB, parameterA);
            }
        } else if (flagr) {
            // 只补了右边界 → 用拟合后的左右边界重新计算中线
            run(0, righty[1], righty[0], parameterB, parameterA);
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
