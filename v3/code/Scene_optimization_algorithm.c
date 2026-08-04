/*
 * Scene_optimization_algorithm.c
 *
 * 场景优化算法模块 — 十字路口检测与补线
 *
 * 三步式架构：
 *   1. 四个独立拐点检测函数（公开，纯输入→输出）
 *   2. FindCrossTurnPoint() 调度四个差分检测
 *   3. CrossLineRepair() 四拐点优先，缺少下拐点时按侧降级拟合补线
 *
 * 拐点定义（row[0]=近车, row[69]=远）：
 *   lefty[0]  = 左下拐点y（近处，左边界向右突变，小y）
 *   lefty[1]  = 左上拐点y（远处，左边界向左突变，大y）
 *   righty[0] = 右下拐点y（近处，右边界向左突变，小y）
 *   righty[1] = 右上拐点y（远处，右边界向右突变，大y）
 */

#include "Scene_optimization_algorithm.h"
#include "Motion Control.h"
#include "zf_common_headfile.h"

// ==================== 可调判定阈值 ====================

#define SC_CROSS_MIN_LOST_ROWS       4   // 十字：任意一侧边界连续丢失的最少行数
#define SC_CROSS_PAIR_ROW_DIFF      30   // 十字：左右同类拐点允许的最大行差
#define SC_CROSS_MAX_GROUPS           4   // 一帧最多保存4组已配对十字
#define SC_UPPER_FIT_POINTS          8   // 仅有上拐点的一侧：向远处取8个真实边界点
#define SC_UPPER_STOP_VALID_ROWS     5   // 向近处补线时，遇到连续5行真实边界后停止
#define SC_RETURN_LINE_MIN_VALID     3   // 归线：截止前至少连续找到3行真实边界
#define SC_RETURN_LINE_JUMP         20   // 归线：真实边界跳到默认值的最小突变量

// ==================== 全局变量 ====================

typedef struct {
    int16 left_down;
    int16 left_up;
    int16 right_down;
    int16 right_up;
    uint8 left_down_found;
    uint8 right_down_found;
} sc_cross_group_t;

static sc_cross_group_t g_cross_groups[SC_CROSS_MAX_GROUPS];
static uint8 g_cross_group_count = 0;

static float parameterB = 0.0f;
static float parameterA = 0.0f;


// ==================== 工具函数 ====================

static int16 sc_abs(int16 v) {
    return v < 0 ? -v : v;
}

/*
 * return_edge_after_cutoff —— 普通弯道边界截止归线
 *
 * 只有满足以下条件才把截止前最后一个真实边界向远处延伸：
 *   1. 截止前至少连续找到 SC_RETURN_LINE_MIN_VALID 行真实边界；
 *   2. 当前边界突然跳到屏幕默认值，跳变量不小于 SC_RETURN_LINE_JUMP；
 *   3. 从当前行到图像末尾始终没有真实边界，并且始终保持默认值。
 *
 * 左右边界独立调用，返回1表示该侧已归线，并通过 cutoff_row 返回起始行。
 */
static uint8 return_edge_after_cutoff(int16 *edge,
                                      const uint8 *boundary_valid,
                                      int16 default_value,
                                      int16 *cutoff_row)
{
    int16 row;
    int16 next_row;
    int16 continuous_valid = 0;

    if (edge == 0 || boundary_valid == 0 || cutoff_row == 0) return 0;
    *cutoff_row = -1;

    for (row = 0; row < MC_IMAGE_H; row++) {
        if (boundary_valid[row]) {
            continuous_valid++;
            continue;
        }

        if (row > 0
         && continuous_valid >= SC_RETURN_LINE_MIN_VALID
         && edge[row] == default_value
         && sc_abs(edge[row] - edge[row - 1]) >= SC_RETURN_LINE_JUMP) {
            uint8 remains_default = 1;

            // 中途只要重新找到真实边界，或不再是默认值，就不是“持续截止”。
            for (next_row = row; next_row < MC_IMAGE_H; next_row++) {
                if (boundary_valid[next_row] || edge[next_row] != default_value) {
                    remains_default = 0;
                    break;
                }
            }

            if (remains_default) {
                int16 cutoff_value = edge[row - 1];
                for (next_row = row; next_row < MC_IMAGE_H; next_row++)
                    edge[next_row] = cutoff_value;
                *cutoff_row = row;
                return 1;
            }
        }

        continuous_valid = 0;
    }
    return 0;
}

// ==================== 公开接口：四个拐点检测函数 ====================

/*
 * FindLeftUpCorner —— 差分法检测左上拐点
 *
 * 条件：左边界突然左移 <-3 → 之后两行稳定 → 拐点在突变行 i
 *       拐点必须是真实白→黑跳变
 *       若已找到下拐点，上拐点必须在其远处（i > down_y）
 * 返回：拐点 y 坐标，未找到返回 -1
 */
int16 FindLeftUpCorner(const int16 *left_edge,
                              const uint8 *boundary_left,
                              int16 valid_start, int16 height, int16 width,
                              int16 down_y)
{
    int16 i;
    int16 H = height;
    int16 W = width;

    if (left_edge == 0 || boundary_left == 0) return -1;
    if (valid_start < 0) valid_start = 0;
    if (valid_start >= H) valid_start = H - 1;

    for (i = valid_start + 1; i < H - 2; i++) {
        if ((left_edge[i] - left_edge[i - 1]) < -3              // 向左突变
         && sc_abs(left_edge[i + 1] - left_edge[i]) < 4
         && sc_abs(left_edge[i + 2] - left_edge[i + 1]) < 4
         && boundary_left[i]
         && left_edge[i] < W - 7
         && (down_y < 0 || i > down_y))                         // 在下方拐点之上（大y=远处）
        {
            return (int16)i;
        }
    }
    return -1;
}

/*
 * FindRightUpCorner —— 差分法检测右上拐点
 *
 * 条件：右边界突然右移 >3 → 之后两行稳定 → 拐点在突变行 i
 *       拐点必须是真实白→黑跳变
 *       若已找到下拐点，上拐点必须在其远处（i > down_y）
 * 返回：拐点 y 坐标，未找到返回 -1
 */
int16 FindRightUpCorner(const int16 *right_edge,
                               const uint8 *boundary_right,
                               int16 valid_start, int16 height, int16 width,
                               int16 down_y)
{
    int16 i;
    int16 H = height;
    (void)width;

    if (right_edge == 0 || boundary_right == 0) return -1;
    if (valid_start < 0) valid_start = 0;
    if (valid_start >= H) valid_start = H - 1;

    for (i = valid_start + 1; i < H - 2; i++) {
        if ((right_edge[i] - right_edge[i - 1]) > 3              // 向右突变
         && sc_abs(right_edge[i + 1] - right_edge[i]) < 4
         && sc_abs(right_edge[i + 2] - right_edge[i + 1]) < 4
         && boundary_right[i]
         && right_edge[i] > 2
         && (down_y < 0 || i > down_y))                          // 在下方拐点之上（大y=远处）
        {
            return (int16)i;
        }
    }
    return -1;
}

/*
 * FindLeftDownCornerFromUp —— 从左上拐点向近处反向找左下拐点
 *
 * 条件与原左下拐点检测相同（连续两行稳定 → 向右突变 >3），
 * 但搜索方向相反：从 up_row 向 row0 扫描，范围为 [0, up_row)。
 * 若未找到上拐点（up_row <= 0）直接返回 -1。
 */
int16 FindLeftDownCornerFromUp(const int16 *left_edge,
                                       const uint8 *boundary_left,
                                       int16 up_row, int16 height, int16 width)
{
    int16 i;
    int16 H = height;
    int16 W = width;

    if (left_edge == 0 || boundary_left == 0) return -1;
    if (up_row <= 0 || up_row > H - 2) return -1;

    for (i = up_row - 1; i >= 1; i--) {
        if (sc_abs(left_edge[i] - left_edge[i - 1]) < 5
         && sc_abs(left_edge[i + 1] - left_edge[i]) < 5
         && (left_edge[i + 2] - left_edge[i + 1]) > 3        // 向右突变
         && boundary_left[i + 1]                              // 真实跳变边界
         && left_edge[i + 1] < W - 8)
        {
            return (int16)(i + 1);
        }
    }
    return -1;
}

/*
 * FindRightDownCornerFromUp —— 从右上拐点向近处反向找右下拐点
 *
 * 条件与原右下拐点检测相同（连续两行稳定 → 向左突变 <-3），
 * 但搜索方向相反：从 up_row 向 row0 扫描，范围为 [0, up_row)。
 * 若未找到上拐点（up_row <= 0）直接返回 -1。
 */
int16 FindRightDownCornerFromUp(const int16 *right_edge,
                                       const uint8 *boundary_right,
                                       int16 up_row, int16 height, int16 width)
{
    int16 i;
    int16 H = height;
    int16 W = width;
    (void)W;

    if (right_edge == 0 || boundary_right == 0) return -1;
    if (up_row <= 0 || up_row > H - 2) return -1;

    for (i = up_row - 1; i >= 1; i--) {
        if (sc_abs(right_edge[i] - right_edge[i - 1]) < 5
         && sc_abs(right_edge[i + 1] - right_edge[i]) < 5
         && (right_edge[i + 2] - right_edge[i + 1]) < -3    // 向左突变
         && boundary_right[i + 1]
         && right_edge[i + 1] > 2)
        {
            return (int16)(i + 1);
        }
    }
    return -1;
}

// ==================== 最小二乘拟合（内部使用） ====================

/*
 * advanced_regression —— 四点最小二乘拟合直线 x = B*y + A
 *
 * type = 1 : 用 g_left_edge[y1~y4] 拟合左边界
 * type = 2 : 用 g_right_edge[y1~y4] 拟合右边界
 * 采样点：下拐点前2行、下拐点、上拐点、上拐点后2行（近→远）
 */
static void advanced_regression(int type, int16 y1, int16 y2, int16 y3, int16 y4)
{
    float x1, x2, x3, x4;
    float sy, sx, syy, syx, d;

    if (type == 1) {
        x1 = (float)g_left_edge[y1];  x2 = (float)g_left_edge[y2];
        x3 = (float)g_left_edge[y3];  x4 = (float)g_left_edge[y4];
    } else {
        x1 = (float)g_right_edge[y1]; x2 = (float)g_right_edge[y2];
        x3 = (float)g_right_edge[y3]; x4 = (float)g_right_edge[y4];
    }

    sy  = (float)(y1 + y2 + y3 + y4);
    sx  = x1 + x2 + x3 + x4;
    syy = (float)(y1*y1 + y2*y2 + y3*y3 + y4*y4);
    syx = (float)(y1)*x1 + (float)(y2)*x2 + (float)(y3)*x3 + (float)(y4)*x4;

    d = 4.0f * syy - sy * sy;
    if (d > 0.01f) {
        parameterB = (4.0f * syx - sy * sx) / d;
        parameterA = (sx - parameterB * sy) / 4.0f;
    } else {
        parameterB = 0.0f;
        parameterA = 0.0f;
    }
}

/*
 * regression_continuous_points —— 连续N点最小二乘拟合 x = B*y + A
 *
 * 仅有某侧上拐点时，从上拐点向远处取连续真实边界点进行拟合。
 * 成功时通过 b、a 返回拟合参数；分母退化时返回0。
 */
static uint8 regression_continuous_points(int type, int16 start, int16 count,
                                          float *b, float *a)
{
    int16 i;
    float sy = 0.0f, sx = 0.0f, syy = 0.0f, syx = 0.0f;
    float d;

    if (b == 0 || a == 0 || count < 2
     || start < 0 || start + count > MC_IMAGE_H)
        return 0;

    for (i = start; i < start + count; i++) {
        float y = (float)i;
        float x = type == 1
                ? (float)g_left_edge[i]
                : (float)g_right_edge[i];
        sy += y;
        sx += x;
        syy += y * y;
        syx += y * x;
    }

    d = (float)count * syy - sy * sy;
    if (d <= 0.01f) return 0;

    *b = ((float)count * syx - sy * sx) / d;
    *a = (sx - (*b) * sy) / (float)count;
    return 1;
}

/*
 * find_upper_repair_start —— 确定单上拐点拟合向近处补线的起始行
 *
 * 从上拐点向row0搜索；找到连续 SC_UPPER_STOP_VALID_ROWS 行真实边界后，
 * 保留这段真实边界，只返回它与上拐点之间缺口的第一行。
 */
static int16 find_upper_repair_start(const uint8 *boundary_valid,
                                     int16 upper_row)
{
    int16 row;
    int16 streak = 0;

    for (row = upper_row - 1; row >= 0; row--) {
        if (boundary_valid[row]) {
            streak++;
            if (streak >= SC_UPPER_STOP_VALID_ROWS)
                return (int16)(row + streak);
        } else {
            streak = 0;
        }
    }
    return 0;
}

/*
 * prepare_hybrid_side_fit —— 为一侧选择拟合方式，但暂不覆盖边界
 *
 * 有上下两个拐点：两个拐点确定4个实际采样位置进行原拟合；
 * 只有上拐点：从上拐点向远处取连续8个真实边界点拟合。
 */
static uint8 prepare_hybrid_side_fit(int type,
                                     uint8 down_flag, int16 down_row,
                                     int16 up_row,
                                     const uint8 *boundary_valid,
                                     int16 *repair_start,
                                     float *b, float *a)
{
    int16 row;

    if (boundary_valid == 0 || repair_start == 0 || b == 0 || a == 0)
        return 0;

    if (down_flag && down_row >= 2 && up_row <= MC_IMAGE_H - 3
     && down_row < up_row) {
        advanced_regression(type,
            down_row - 2, down_row, up_row, up_row + 2);
        *repair_start = down_row;
        *b = parameterB;
        *a = parameterA;
        return 1;
    }

    if (up_row < 0 || up_row + SC_UPPER_FIT_POINTS > MC_IMAGE_H)
        return 0;
    for (row = up_row; row < up_row + SC_UPPER_FIT_POINTS; row++) {
        if (!boundary_valid[row]) return 0;
    }
    if (!regression_continuous_points(
            type, up_row, SC_UPPER_FIT_POINTS, b, a))
        return 0;

    *repair_start = find_upper_repair_start(boundary_valid, up_row);
    return 1;
}

/*
 * repair_cross_center —— 用近处真实车道中点拟合直行中线
 *
 * 左右边界分别拟合时拐点高度可能不同，若直接逐行取平均会拉偏中线。
 * row0=近车，因此只取十字入口 startline 之前的真实左右边界中点，
 * 做最小二乘得到入弯方向，再向四拐点之间延伸，保证近端连续。
 */
static uint8 repair_cross_center(int16 startline, int16 endline)
{
    int16 row;
    int16 n = 0;
    float sy = 0.0f, sx = 0.0f, syy = 0.0f, syx = 0.0f;
    float d, b, a;

    for (row = 0; row < startline; row++) {
        // 搜线内部已镜像为小车视角：g_left=小车左(大列号)、g_right=小车右(小列号)，宽度取绝对值。
        if (g_boundary_left[row] && g_boundary_right[row]
         && sc_abs(g_right_edge[row] - g_left_edge[row]) < MC_IMAGE_W * 3 / 4) {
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

// ==================== 补线执行（内部使用） ====================

/*
 * run —— 用直线 x = b*y + a 覆盖边界/中线
 *
 * type = 1 : 补左边界
 * type = 2 : 补右边界（越界时设 0 作为丢线标记）
 * type = 0 : 补中线 = (左+右)/2
 */
static void run(int type, int16 startline, int16 endline, float b, float a)
{
    int16 i, max_col = MC_IMAGE_W - 1;

    for (i = startline; i < endline; i++) {
        int16 val;
        if (type == 0) {
            val = (int16)((g_left_edge[i] + g_right_edge[i]) / 2);
            if (val < 0) val = 0;
            else if (val > max_col) val = max_col;
            g_center_line[i] = val;
            continue;
        }

        val = (int16)(b * (float)i + a);
        if (type == 1) {
            if (val < 0 || val > max_col) val = max_col;
            g_left_edge[i] = val;
        } else {
            if (val < 0 || val > max_col) val = 0;
            g_right_edge[i] = val;
        }
    }
}



// ==================== 第一步：拐点检测调度 ====================

/*
 * FindCrossTurnPoint —— 调度四个差分拐点检测
 *
 * 流程：
 *   1. 计算左右最长白列有效起始行
 *   2. 调用四个检测函数（纯输入→输出）
 *   3. 仅将差分法找到的结果存入 lefty[] / righty[] + 标志位
 */
void FindCrossTurnPoint(void)
{
    int16 H = MC_IMAGE_H;
    int16 W = MC_IMAGE_W;
    int16 left_search = -1;
    int16 right_search = -1;
    int16 left_up;
    int16 right_up;

    // 复位所有拐点标志和坐标
    g_cross_group_count = 0;

    // 计算有效起始行（row0=近车，白列从 row0 开始向下延伸）
    (void)H;
    (void)W;

    // ── 差分法检测四个拐点：先找上拐点（无依赖），再从上拐点向近处反向找下拐点 ──
    while (g_cross_group_count < SC_CROSS_MAX_GROUPS) {
        left_up = FindLeftUpCorner(g_left_edge, g_boundary_left,
                                   left_search, H, W, -1);
        right_up = FindRightUpCorner(g_right_edge, g_boundary_right,
                                     right_search, H, W, -1);
        if (left_up < 0 || right_up < 0) break;

        if (sc_abs(left_up - right_up) > SC_CROSS_PAIR_ROW_DIFF) {
            if (left_up < right_up) left_search = left_up;
            else right_search = right_up;
            continue;
        }

        g_cross_groups[g_cross_group_count].left_up = left_up;
        g_cross_groups[g_cross_group_count].right_up = right_up;
        g_cross_groups[g_cross_group_count].left_down =
            FindLeftDownCornerFromUp(g_left_edge, g_boundary_left,
                                     left_up, H, W);
        g_cross_groups[g_cross_group_count].right_down =
            FindRightDownCornerFromUp(g_right_edge, g_boundary_right,
                                      right_up, H, W);
        g_cross_groups[g_cross_group_count].left_down_found =
            g_cross_groups[g_cross_group_count].left_down >= 0;
        g_cross_groups[g_cross_group_count].right_down_found =
            g_cross_groups[g_cross_group_count].right_down >= 0;
        g_cross_group_count++;
        left_search = left_up;
        right_search = right_up;
    }
}

// ==================== 第二步：十字补线 ====================

/*
 * CrossLineRepair —— 十字触发判定 + 拟合补线
 *
 * 四拐点完整补线条件：
 *   左右边界分别统计连续丢线，任意一侧最长丢线 >= 4，
 *   四个差分拐点全部找到，
 *   且四拐点成对（左右上/下拐点行差 ≤ 30）
 *
 * 混合补线条件：
 *   左右上拐点均由差分法找到，且行差 ≤ 30。
 *   某侧有上下两个拐点时，使用两个拐点确定的4个采样点；
 *   某侧只有上拐点时，使用上拐点远端连续8个真实边界点。
 */
static uint8 repair_cross_group(const sc_cross_group_t *group)
{
    int16 i;
    int16 lefty[2];
    int16 righty[2];
    uint8 l_down_flag;
    uint8 r_down_flag;
    uint8 l_up_flag;
    uint8 r_up_flag;
    uint8 sc_a = 0;
    uint8 flagl = 0;
    uint8 flagr = 0;
    uint8 left_current_lost = 0;
    uint8 right_current_lost = 0;
    uint8 left_longest_lost = 0;
    uint8 right_longest_lost = 0;
    uint8 four_corner_trigger;

    if (group == 0) return 0;
    lefty[0] = group->left_down;
    lefty[1] = group->left_up;
    righty[0] = group->right_down;
    righty[1] = group->right_up;
    l_down_flag = group->left_down_found;
    r_down_flag = group->right_down_found;
    l_up_flag = 1;
    r_up_flag = 1;

    // ── 左右边界独立统计最大连续丢线行数 ──
    for (i = 0; i < MC_IMAGE_H; i++) {
        if (!g_boundary_left[i]) {
            left_current_lost++;
            if (left_current_lost > left_longest_lost) {
                left_longest_lost = left_current_lost;
            }
        } else {
            left_current_lost = 0;
        }

        if (!g_boundary_right[i]) {
            right_current_lost++;
            if (right_current_lost > right_longest_lost) {
                right_longest_lost = right_current_lost;
            }
        } else {
            right_current_lost = 0;
        }
    }
    sc_a = left_longest_lost > right_longest_lost
         ? left_longest_lost : right_longest_lost;

    // ── 触发判定 ──
    // row0=近车：下拐点(小y) < 上拐点(大y)
    four_corner_trigger = (sc_a >= SC_CROSS_MIN_LOST_ROWS
            && l_down_flag && l_up_flag && r_down_flag && r_up_flag
            && lefty[0] < lefty[1] && righty[0] < righty[1]
            && sc_abs(lefty[1] - righty[1]) <= SC_CROSS_PAIR_ROW_DIFF
            && sc_abs(lefty[0] - righty[0]) <= SC_CROSS_PAIR_ROW_DIFF);

    if (four_corner_trigger) {
        // 四拐点完整有效：保持原来的4采样点拟合与直行中线拟合。
        if (lefty[0] >= 2 && lefty[1] <= MC_IMAGE_H - 3
         && lefty[0] < lefty[1]) {
            advanced_regression(1,
                lefty[0] - 2, lefty[0], lefty[1], lefty[1] + 2);
            run(1, lefty[0], lefty[1], parameterB, parameterA);
            flagl = 1;
        }

        if (righty[0] >= 2 && righty[1] <= MC_IMAGE_H - 3
         && righty[0] < righty[1]) {
            advanced_regression(2,
                righty[0] - 2, righty[0], righty[1], righty[1] + 2);
            run(2, righty[0], righty[1], parameterB, parameterA);
            flagr = 1;
        }

        if (flagl && flagr) {
            int16 start = lefty[0] < righty[0] ? lefty[0] : righty[0];
            int16 end = lefty[1] > righty[1] ? lefty[1] : righty[1];
            if (!repair_cross_center(start, end))
                run(0, start, end, 0.0f, 0.0f);
        } else if (flagl) {
            run(0, lefty[0], lefty[1], 0.0f, 0.0f);
        } else if (flagr) {
            run(0, righty[0], righty[1], 0.0f, 0.0f);
        }
        return (uint8)(flagl || flagr);
    }

    /*
     * 四拐点条件未通过时，只要左右上拐点都可靠，就左右独立选择拟合方式：
     *   - 该侧上下拐点成对：仍用两个拐点确定的4个采样点；
     *   - 该侧只有上拐点：改用上拐点远端连续8个真实边界点。
     */
    if (l_up_flag && r_up_flag
     && sc_abs(lefty[1] - righty[1]) <= SC_CROSS_PAIR_ROW_DIFF) {
        int16 left_start, right_start;
        float left_b, left_a, right_b, right_a;
        uint8 left_ready;
        uint8 right_ready;

        left_ready = prepare_hybrid_side_fit(
            1, l_down_flag, lefty[0], lefty[1], g_boundary_left,
            &left_start, &left_b, &left_a);
        right_ready = prepare_hybrid_side_fit(
            2, r_down_flag, righty[0], righty[1], g_boundary_right,
            &right_start, &right_b, &right_a);

        // 两侧拟合参数都可靠后才真正覆盖，避免只补一边造成中线偏移。
        if (left_ready && right_ready) {
            int16 start = left_start < right_start ? left_start : right_start;
            int16 end = lefty[1] > righty[1] ? lefty[1] : righty[1];

            run(1, left_start, lefty[1], left_b, left_a);
            run(2, right_start, righty[1], right_b, right_a);
            flagl = 1;
            flagr = 1;

            // 与上位机一致：任意一侧发生补线的行都重新取左右边界平均。
            for (i = start; i < end; i++) {
                if ((i >= left_start && i < lefty[1])
                 || (i >= right_start && i < righty[1])) {
                    g_center_line[i] =
                        (int16)((g_left_edge[i] + g_right_edge[i]) / 2);
                }
            }
            return 1;
        }
    }
    return 0;
}

/*
 * BoundaryReturnLineRepair —— 非十字帧的普通弯道归线
 *
 * 左右边界分别判断、分别延伸。任意一侧归线后，都重新计算受影响行的中线。
 * 默认值沿用最长白列搜线结果（小车视角）：左边界为 MC_IMAGE_W-1(187)，右边界为 0。
 */
uint8 CrossLineRepair(void)
{
    uint8 group_index;
    uint8 repaired = 0;

    for (group_index = 0;
         group_index < g_cross_group_count;
         group_index++) {
        if (repair_cross_group(&g_cross_groups[group_index]))
            repaired = 1;
    }
    return repaired;
}

void BoundaryReturnLineRepair(void)
{
    int16 row;
    int16 left_cutoff = -1;
    int16 right_cutoff = -1;
    int16 center_start;
    uint8 left_returned;
    uint8 right_returned;

    // 搜线内部已镜像为小车视角：g_left_edge=小车左(数组大列号侧,兜底187)，
    // g_right_edge=小车右(数组小列号侧,兜底0)，默认值参数随侧别对应。
    left_returned = return_edge_after_cutoff(
        g_left_edge, g_boundary_left, MC_IMAGE_W - 1, &left_cutoff);
    right_returned = return_edge_after_cutoff(
        g_right_edge, g_boundary_right, 0, &right_cutoff);

    if (!left_returned && !right_returned) return;

    if (left_returned && right_returned)
        center_start = left_cutoff < right_cutoff ? left_cutoff : right_cutoff;
    else
        center_start = left_returned ? left_cutoff : right_cutoff;

    for (row = center_start; row < MC_IMAGE_H; row++)
        g_center_line[row] = (g_left_edge[row] + g_right_edge[row]) / 2;
}
