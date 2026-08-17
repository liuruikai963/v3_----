/*
 * Scene_optimization_algorithm.c
 *
 * 场景优化算法模块 — 十字路口检测与补线
 *
 * 三步式架构：
 *   1. 四个独立拐点检测函数（公开，纯输入→输出）
 *   2. FindCrossTurnPoint() 调度四个差分检测
 *   3. CrossLineRepair() 四拐点优先，缺少下拐点时按侧降级拟合补线
 *   4. 斜入十字：判型/二次扫线/尖点/有效性/合并（DiagonalCross* 系列，封装可复用）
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
#include <string.h>

// ==================== 可调判定阈值 ====================

#define SC_CROSS_MIN_LOST_ROWS       4   // 十字：任意一侧边界连续丢失的最少行数
#define SC_CROSS_PAIR_ROW_DIFF      30   // 十字：左右同类拐点允许的最大行差
#define SC_CROSS_MAX_GROUPS           4   // 一帧最多保存4组已配对十字
#define SC_UPPER_FIT_POINTS          8   // 仅有上拐点的一侧：向远处取8个真实边界点
#define SC_UPPER_STOP_VALID_ROWS    10   // 向近处补线时，遇到连续10行真实边界后停止（与上位机一致）
#define SC_RETURN_LINE_MIN_VALID     3   // 归线：截止前至少连续找到3行真实边界
#define SC_RETURN_LINE_JUMP         20   // 归线：真实边界跳到默认值的最小突变量

// ==================== 斜入十字参数（与上位机一致） ====================

#define SC_DIAG_SCAN_END           60   // 判型扫描行数上限：i ∈ [1, 60)
#define SC_DIAG_SPLIT              30   // 判型近/远半场分界：i<30 近场投票，i>=30 远场一击
#define SC_DIAG_VOTE_THRESHOLD      8   // 判型阈值：cnt > 8 触发（等价9行阈值）
#define SC_DIAG_BIAS               34   // 越线比较偏置：左斜入右线 +bias、右斜入左线 -bias
#define SC_DIAG_CORNER_START        5   // 二次扫线起始行
#define SC_DIAG_CORNER_END         65   // 二次扫线结束行（扫到第64行）
#define SC_DIAG_CORNER_JUMP        15   // 二次扫线突变阈值
#define SC_DIAG_COL_DIFF_MAX       45   // 有效性：新上拐点与下拐点列差上限
#define SC_DIAG_VALID_ROWS_WIN     20   // 有效性：按斜入侧统计的底部行窗口
#define SC_DIAG_VALID_ROWS_MIN     15   // 有效性：窗口内有效行数需 > 此值（即≥16）
#define SC_DIAG_SHARP_ROWS          2   // 有效性：尖点上下各需单调的行数（允许相等）

// ==================== 全局变量 ====================

typedef struct {
    int16 left_down;
    int16 left_up;
    int16 right_down;
    int16 right_up;
    uint8 left_down_found;
    uint8 right_down_found;
    uint8 left_up_found;
    uint8 right_up_found;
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
          if (sc_abs(left_edge[i] - left_edge[i - 1]) < 3
           && sc_abs(left_edge[i + 1] - left_edge[i]) < 3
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
          if (sc_abs(right_edge[i] - right_edge[i - 1]) < 3
           && sc_abs(right_edge[i + 1] - right_edge[i]) < 3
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
    int16 left_ups[SC_CROSS_MAX_GROUPS * 2];
    int16 right_ups[SC_CROSS_MAX_GROUPS * 2];
    int8 left_up_count = 0;
    int8 right_up_count = 0;
    int8 paired_left[SC_CROSS_MAX_GROUPS * 2] = {0};
    int8 paired_right[SC_CROSS_MAX_GROUPS * 2] = {0};
    int16 search = -1;
    int8 li = 0;
    int8 ri = 0;

    g_cross_group_count = 0;

    // ── 第一步：收集所有左上拐点 ──
    search = -1;
    while (left_up_count < SC_CROSS_MAX_GROUPS * 2) {
        int16 up = FindLeftUpCorner(g_left_edge, g_boundary_left,
                                    search, H, W, -1);
        if (up < 0) break;
        left_ups[left_up_count++] = up;
        search = up;
    }

    // ── 第二步：收集所有右上拐点 ──
    search = -1;
    while (right_up_count < SC_CROSS_MAX_GROUPS * 2) {
        int16 up = FindRightUpCorner(g_right_edge, g_boundary_right,
                                     search, H, W, -1);
        if (up < 0) break;
        right_ups[right_up_count++] = up;
        search = up;
    }

    // ── 第三步：双拐点配对（左右上拐点行差 ≤ 30）──
    while (li < left_up_count && ri < right_up_count
           && g_cross_group_count < SC_CROSS_MAX_GROUPS) {
        int16 lu = left_ups[li];
        int16 ru = right_ups[ri];
        if (sc_abs(lu - ru) > SC_CROSS_PAIR_ROW_DIFF) {
            if (lu < ru) li++;
            else ri++;
            continue;
        }

        g_cross_groups[g_cross_group_count].left_up = lu;
        g_cross_groups[g_cross_group_count].right_up = ru;
        g_cross_groups[g_cross_group_count].left_down =
            FindLeftDownCornerFromUp(g_left_edge, g_boundary_left, lu, H, W);
        g_cross_groups[g_cross_group_count].right_down =
            FindRightDownCornerFromUp(g_right_edge, g_boundary_right, ru, H, W);
        g_cross_groups[g_cross_group_count].left_down_found =
            g_cross_groups[g_cross_group_count].left_down >= 0;
        g_cross_groups[g_cross_group_count].right_down_found =
            g_cross_groups[g_cross_group_count].right_down >= 0;
        g_cross_groups[g_cross_group_count].left_up_found = 1;
        g_cross_groups[g_cross_group_count].right_up_found = 1;
        g_cross_group_count++;
        paired_left[li] = 1;
        paired_right[ri] = 1;
        li++;
        ri++;
    }
    // 未配对的上拐点也生成单侧拐点组：供“单侧上下拐点对”补线使用
    // （仅当该侧同时找到下拐点时才在 repair_cross_group 中触发补线）。
    for (li = 0; li < left_up_count; li++) {
        if (paired_left[li] || g_cross_group_count >= SC_CROSS_MAX_GROUPS)
            continue;
        g_cross_groups[g_cross_group_count].left_up = left_ups[li];
        g_cross_groups[g_cross_group_count].left_down =
            FindLeftDownCornerFromUp(g_left_edge, g_boundary_left,
                                     left_ups[li], H, W);
        g_cross_groups[g_cross_group_count].left_down_found =
            g_cross_groups[g_cross_group_count].left_down >= 0;
        g_cross_groups[g_cross_group_count].left_up_found = 1;
        g_cross_groups[g_cross_group_count].right_down = -1;
        g_cross_groups[g_cross_group_count].right_up = -1;
        g_cross_groups[g_cross_group_count].right_down_found = 0;
        g_cross_groups[g_cross_group_count].right_up_found = 0;
        g_cross_group_count++;
    }
    for (ri = 0; ri < right_up_count; ri++) {
        if (paired_right[ri] || g_cross_group_count >= SC_CROSS_MAX_GROUPS)
            continue;
        g_cross_groups[g_cross_group_count].right_up = right_ups[ri];
        g_cross_groups[g_cross_group_count].right_down =
            FindRightDownCornerFromUp(g_right_edge, g_boundary_right,
                                      right_ups[ri], H, W);
        g_cross_groups[g_cross_group_count].right_down_found =
            g_cross_groups[g_cross_group_count].right_down >= 0;
        g_cross_groups[g_cross_group_count].right_up_found = 1;
        g_cross_groups[g_cross_group_count].left_down = -1;
        g_cross_groups[g_cross_group_count].left_up = -1;
        g_cross_groups[g_cross_group_count].left_down_found = 0;
        g_cross_groups[g_cross_group_count].left_up_found = 0;
        g_cross_group_count++;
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
    uint8 single_side_pair;

    if (group == 0) return 0;
    lefty[0] = group->left_down;
    lefty[1] = group->left_up;
    righty[0] = group->right_down;
    righty[1] = group->right_up;
    l_down_flag = group->left_down_found;
    r_down_flag = group->right_down_found;
    l_up_flag = group->left_up_found;
    r_up_flag = group->right_up_found;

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
     * 四拐点条件未通过时降级补线（双上拐点配对组 或 单侧上下拐点对）：
     *   - 该侧上下拐点成对：仍用两个拐点确定的4个采样点；
     *   - 该侧只有上拐点（缺下拐点）：改用上拐点远端连续8个真实边界点。
     * 注：单上拐点（无配对下拐点）仍不补线。
     */
    single_side_pair =
        (l_down_flag && l_up_flag && lefty[0] >= 2
         && lefty[1] <= MC_IMAGE_H - 3 && lefty[0] < lefty[1])
     || (r_down_flag && r_up_flag && righty[0] >= 2
         && righty[1] <= MC_IMAGE_H - 3 && righty[0] < righty[1]);

    if ((l_up_flag && r_up_flag) || single_side_pair) {
        int16 left_start = 0, right_start = 0;
        float left_b = 0.0f, left_a = 0.0f, right_b = 0.0f, right_a = 0.0f;
        uint8 left_ready = 0;
        uint8 right_ready = 0;
        int16 start, end;

        if (l_up_flag) {
            left_ready = prepare_hybrid_side_fit(
                1, l_down_flag, lefty[0], lefty[1], g_boundary_left,
                &left_start, &left_b, &left_a);
        }
        if (r_up_flag) {
            right_ready = prepare_hybrid_side_fit(
                2, r_down_flag, righty[0], righty[1], g_boundary_right,
                &right_start, &right_b, &right_a);
        }

        // 与上位机一致：至少一侧ready就补那侧，不要求两侧都ready。
        if (left_ready || right_ready) {
            if (left_ready) {
                run(1, left_start, lefty[1], left_b, left_a);
                flagl = 1;
            }
            if (right_ready) {
                run(2, right_start, righty[1], right_b, right_a);
                flagr = 1;
            }

            // 任意一侧发生补线的行都重新取左右边界平均。
            start = MC_IMAGE_H;
            end = 0;
            if (left_ready) {
                if (left_start < start) start = left_start;
                if (lefty[1] > end) end = lefty[1];
            }
            if (right_ready) {
                if (right_start < start) start = right_start;
                if (righty[1] > end) end = righty[1];
            }
            for (i = start; i < end; i++) {
                if ((left_ready && i >= left_start && i < lefty[1])
                 || (right_ready && i >= right_start && i < righty[1])) {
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

// ==================== 斜入十字：判型 / 找拐点 / 有效性 / 整帧处理 ====================

/* 斜入原始边界/ok 备份（供有效性检查与“无效回退普通十字”使用） */
static int16 g_diag_raw_left[MC_IMAGE_H];
static int16 g_diag_raw_right[MC_IMAGE_H];
static int16 g_diag_raw_center[MC_IMAGE_H];
static uint8 g_diag_raw_left_found[MC_IMAGE_H];
static uint8 g_diag_raw_right_found[MC_IMAGE_H];

uint8 g_diag_state = 0;   /* 0无 1左有效 2右有效 3左无效 4右无效 */
uint8 g_diag_zone = 0;    /* 0近半场 1远半场 */

static uint8 diag_left_found(const int16 *left, const uint8 *left_found,
                             int16 width, int16 row)
{
    return left_found[row] && left[row] < width - 2;
}

static uint8 diag_right_found(const int16 *right, const uint8 *right_found,
                              int16 row)
{
    return right_found[row] && right[row] > 1;
}

static void diag_save_raw(void)
{
    memcpy(g_diag_raw_left, g_left_edge,
           (size_t)MC_IMAGE_H * sizeof(int16));
    memcpy(g_diag_raw_right, g_right_edge,
           (size_t)MC_IMAGE_H * sizeof(int16));
    memcpy(g_diag_raw_center, g_center_line,
           (size_t)MC_IMAGE_H * sizeof(int16));
    memcpy(g_diag_raw_left_found, g_boundary_left,
           (size_t)MC_IMAGE_H * sizeof(uint8));
    memcpy(g_diag_raw_right_found, g_boundary_right,
           (size_t)MC_IMAGE_H * sizeof(uint8));
}

static void diag_restore_raw(void)
{
    memcpy(g_left_edge, g_diag_raw_left,
           (size_t)MC_IMAGE_H * sizeof(int16));
    memcpy(g_right_edge, g_diag_raw_right,
           (size_t)MC_IMAGE_H * sizeof(int16));
    memcpy(g_center_line, g_diag_raw_center,
           (size_t)MC_IMAGE_H * sizeof(int16));
    memcpy(g_boundary_left, g_diag_raw_left_found,
           (size_t)MC_IMAGE_H * sizeof(uint8));
    memcpy(g_boundary_right, g_diag_raw_right_found,
           (size_t)MC_IMAGE_H * sizeof(uint8));
}

/*
 * DiagonalCrossDetect —— 斜入十字判型（纯函数）
 *
 * 移植上位机 _detect_diagonal_cross：
 *   近半场（i < SC_DIAG_SPLIT）逐行投票；强特征（底部对侧线真实存在）置9再+1；
 *   远半场命中一次即 break 定型（zone=1）。
 *   左斜入：底部右线丢、左线在，上方右线 +bias 越过近端中线；
 *   右斜入：镜像，左线 -bias 越过近端中线。
 */
uint8 DiagonalCrossDetect(const int16 *left, const int16 *right,
                          const int16 *center,
                          const uint8 *left_found, const uint8 *right_found,
                          int16 height, int16 width, uint8 *zone)
{
    int16 i;
    int16 scan_end = SC_DIAG_SCAN_END;
    int16 split = SC_DIAG_SPLIT;
    int8 cnt_left = 0;
    int8 cnt_right = 0;
    uint8 zone_out = 0;

    if (left == 0 || right == 0 || center == 0
     || left_found == 0 || right_found == 0) {
        if (zone) *zone = 0;
        return SC_DIAG_NONE;
    }
    if (scan_end > height) scan_end = height;
    if (split > scan_end) split = scan_end;

    for (i = 1; i < scan_end; i++) {
        if (i < split) {
            /* ── 近半场：逐行投票 ── */
            uint8 left_hit =
                ((!right_found[i] && diag_left_found(left, left_found, width, i)
                  && !right_found[4] && !right_found[5] && !right_found[6]
                  && i + 2 < height
                  && right[i + 1] + SC_DIAG_BIAS > center[0]
                  && right[i + 2] + SC_DIAG_BIAS > center[1])
              || (!right_found[4] && !right_found[5] && !right_found[6]
                  && right[i] + SC_DIAG_BIAS > center[15]
                  && right[i] + SC_DIAG_BIAS > center[17]
                  && right[i - 1] + SC_DIAG_BIAS > center[17]));

            if (left_hit) {
                if (!right_found[4] && !right_found[5] && !right_found[6]
                 && right[i] + SC_DIAG_BIAS > center[15]
                 && right[i] + SC_DIAG_BIAS > center[17]
                 && right[i - 1] + SC_DIAG_BIAS > center[17]
                 && diag_left_found(left, left_found, width, 4)
                 && diag_left_found(left, left_found, width, 5)
                 && diag_left_found(left, left_found, width, 6))
                    cnt_left = 9;
                cnt_left++;
            } else {
                uint8 right_hit =
                    ((!left_found[i] && diag_right_found(right, right_found, i)
                      && !left_found[4] && !left_found[5] && !left_found[6]
                      && i + 2 < height
                      && left[i + 1] - SC_DIAG_BIAS < center[0]
                      && left[i + 2] - SC_DIAG_BIAS < center[1])
                  || (!left_found[4] && !left_found[5] && !left_found[6]
                      && left[i] - SC_DIAG_BIAS < center[15]
                      && left[i] - SC_DIAG_BIAS < center[17]
                      && left[i - 1] - SC_DIAG_BIAS < center[17]));

                if (right_hit) {
                    if (!left_found[4] && !left_found[5] && !left_found[6]
                     && left[i] - SC_DIAG_BIAS < center[15]
                     && left[i] - SC_DIAG_BIAS < center[17]
                     && left[i - 1] - SC_DIAG_BIAS < center[17]
                     && diag_right_found(right, right_found, 4)
                     && diag_right_found(right, right_found, 5)
                     && diag_right_found(right, right_found, 6))
                        cnt_right = 9;
                    cnt_right++;
                }
            }
        } else {
            /* ── 远半场：命中一次即定型 ── */
            if (!right_found[4] && !right_found[5] && !right_found[6]
             && right[i] + SC_DIAG_BIAS > center[15]
             && right[i] + SC_DIAG_BIAS > center[17]
             && right[i - 1] + SC_DIAG_BIAS > center[17]
             && diag_left_found(left, left_found, width, 4)
             && diag_left_found(left, left_found, width, 5)
             && diag_left_found(left, left_found, width, 6)) {
                cnt_left = 9;
                zone_out = 1;
                break;
            }
            if (!left_found[4] && !left_found[5] && !left_found[6]
             && left[i] - SC_DIAG_BIAS < center[15]
             && left[i] - SC_DIAG_BIAS < center[17]
             && left[i - 1] - SC_DIAG_BIAS < center[17]
             && diag_right_found(right, right_found, 4)
             && diag_right_found(right, right_found, 5)
             && diag_right_found(right, right_found, 6)) {
                cnt_right = 9;
                zone_out = 1;
                break;
            }
        }
    }

    if (zone) *zone = zone_out;
    if (cnt_left > SC_DIAG_VOTE_THRESHOLD
     && cnt_right < SC_DIAG_VOTE_THRESHOLD)
        return SC_DIAG_LEFT;
    if (cnt_right > SC_DIAG_VOTE_THRESHOLD
     && cnt_left < SC_DIAG_VOTE_THRESHOLD)
        return SC_DIAG_RIGHT;
    return SC_DIAG_NONE;
}

/*
 * DiagonalCrossFindUpperCorner —— 二次扫线找新上拐点（就地交换错位边界）
 *
 * 左斜入：右边界突变增大 >jump → 错位右线还给左边界；
 * 右斜入：左边界突变减小 <-jump → 错位左线还给右边界。
 * 返回第一个突变行（新上拐点）；未找到返回 -1。
 */
int16 DiagonalCrossFindUpperCorner(int16 *left, int16 *right, int16 *center,
                                   uint8 *left_found, uint8 *right_found,
                                   int16 height, int16 width, uint8 diag_type)
{
    int16 i;
    int16 start_row = SC_DIAG_CORNER_START;
    int16 scan_end = SC_DIAG_CORNER_END;
    int16 jump = SC_DIAG_CORNER_JUMP;
    int16 guai = -1;
    int16 t = 0;
    (void)width;

    if (start_row > height) start_row = height;
    if (scan_end > height) scan_end = height;

    if (diag_type == SC_DIAG_LEFT) {
        for (i = start_row; i < scan_end; i++) {
            if ((right[i] - right[i - 1]) > jump
             && (right[i] - right[i - 2]) > jump) {
                left[i] = right[i];
                right[i] = right[i - 1];
                left_found[i] = 1;
                right_found[i] = 1;
                if (t == 0) guai = i;
                t++;
                center[i] = (int16)((left[i] + right[i]) / 2);
            }
        }
    } else if (diag_type == SC_DIAG_RIGHT) {
        for (i = start_row; i < scan_end; i++) {
            if ((left[i] - left[i - 1]) < -jump
             && (left[i] - left[i - 2]) < -jump) {
                right[i] = left[i];
                left[i] = left[i - 1];
                left_found[i] = 1;
                right_found[i] = 1;
                if (t == 0) guai = i;
                t++;
                center[i] = (int16)((left[i] + right[i]) / 2);
            }
        }
    }
    return guai;
}

/*
 * DiagonalCrossFindSharpCorner —— 边界尖点（局部极值，方向突变点）
 *
 * mode 0：局部极大（列号先升后降，右斜入的右下拐点）；
 * mode 1：局部极小（列号先降后升，左斜入的左下拐点）。
 * 允许平顶/平底（相等），但要求至少一侧严格变化（排除纯平段）。
 */
int16 DiagonalCrossFindSharpCorner(const int16 *edge, const uint8 *found,
                                   int16 end_row, uint8 mode)
{
    int16 i;
    int16 best = -1;

    if (edge == 0 || found == 0) return -1;

    for (i = 1; i < end_row - 1; i++) {
        if (!(found[i - 1] && found[i] && found[i + 1])) continue;
        if (mode == 0) {
            if (edge[i - 1] <= edge[i] && edge[i] >= edge[i + 1]
             && (edge[i - 1] < edge[i] || edge[i] > edge[i + 1]))
                best = i;
        } else {
            if (edge[i - 1] >= edge[i] && edge[i] <= edge[i + 1]
             && (edge[i - 1] > edge[i] || edge[i] < edge[i + 1]))
                best = i;
        }
    }
    return best;
}

/*
 * DiagonalCrossValidate —— 斜入有效性（移植上位机 process 的有效性块）
 *
 * 1=未找到新上拐点  2=有效行不足  3=未找到下拐点  4=尖度不足  5=列差超限
 */
uint8 DiagonalCrossValidate(const int16 *left, const int16 *right,
                            const int16 *center,
                            const uint8 *left_found, const uint8 *right_found,
                            const uint8 *raw_left_found, const uint8 *raw_right_found,
                            int16 height, int16 width,
                            uint8 diag_type, int16 upper_row,
                            int16 *invalid_code)
{
    int16 i;
    int16 win = SC_DIAG_VALID_ROWS_WIN;
    int16 rows = SC_DIAG_SHARP_ROWS;
    int16 count = 0;
    int16 down;
    const int16 *edge;
    const uint8 *side_raw;
    uint8 decreasing;
    (void)center;
    (void)width;

    if (invalid_code) *invalid_code = 0;

    if (upper_row <= 0) {
        if (invalid_code) *invalid_code = 1;
        return 1;
    }

    /* 有效行：右斜入看右边界、左斜入看左边界，底部 win 行原始 ok 计数 > min */
    side_raw = (diag_type == SC_DIAG_RIGHT) ? raw_right_found : raw_left_found;
    if (win > height) win = height;
    for (i = 0; i < win; i++)
        if (side_raw[i]) count++;
    if (count <= SC_DIAG_VALID_ROWS_MIN) {
        if (invalid_code) *invalid_code = 2;
        return 2;
    }

    /* 下拐点（边界尖点） */
    if (diag_type == SC_DIAG_RIGHT) {
        edge = right;
        decreasing = 1;
    } else {
        edge = left;
        decreasing = 0;
    }
    down = DiagonalCrossFindSharpCorner(
        edge, diag_type == SC_DIAG_RIGHT ? right_found : left_found,
        upper_row, diag_type == SC_DIAG_RIGHT ? 0u : 1u);
    if (down < 0) {
        if (invalid_code) *invalid_code = 3;
        return 3;
    }

    /* 尖度：尖点上下 rows 行单调（允许相等） */
    if (down + rows < height && down - rows >= 0) {
        int16 k;
        uint8 above_ok = 1;
        uint8 below_ok = 1;
        for (k = 0; k < rows - 1; k++) {
            int16 a1 = edge[down + 1 + k];
            int16 a2 = edge[down + 2 + k];
            int16 b1 = edge[down - 1 - k];
            int16 b2 = edge[down - 2 - k];
            if (decreasing) {
                if (!(a1 >= a2)) above_ok = 0;
                if (!(b1 >= b2)) below_ok = 0;
            } else {
                if (!(a1 <= a2)) above_ok = 0;
                if (!(b1 <= b2)) below_ok = 0;
            }
        }
        if (!(above_ok && below_ok)) {
            if (invalid_code) *invalid_code = 4;
            return 4;
        }
    } else {
        if (invalid_code) *invalid_code = 4;
        return 4;
    }

    /* 列差 ≤ 上限 */
    {
        int16 col_up = diag_type == SC_DIAG_RIGHT
                     ? right[upper_row] : left[upper_row];
        int16 col_down = diag_type == SC_DIAG_RIGHT
                       ? right[down] : left[down];
        int16 diff = col_up > col_down ? col_up - col_down : col_down - col_up;
        if (diff > SC_DIAG_COL_DIFF_MAX) {
            if (invalid_code) *invalid_code = 5;
            return 5;
        }
    }

    return 0;
}

/* 把斜入新拐点合并进拐点组：只补斜入侧，对侧不参与补线 */
static void diag_merge_group(uint8 diag_type, int16 upper, int16 lower)
{
    uint8 i;
    uint8 side_done = 0;

    for (i = 0; i < g_cross_group_count; i++) {
        sc_cross_group_t *g = &g_cross_groups[i];
        if (diag_type == SC_DIAG_RIGHT) {
            if (g->right_down >= 0 || g->right_up >= 0) {
                g->right_down = lower;
                g->right_up = upper;
                g->right_down_found = 1;
                g->right_up_found = 1;
                g->left_down_found = 0;
                g->left_up_found = 0;
                side_done = 1;
                break;
            }
        } else {
            if (g->left_down >= 0 || g->left_up >= 0) {
                g->left_down = lower;
                g->left_up = upper;
                g->left_down_found = 1;
                g->left_up_found = 1;
                g->right_down_found = 0;
                g->right_up_found = 0;
                side_done = 1;
                break;
            }
        }
    }

    if (!side_done && g_cross_group_count < SC_CROSS_MAX_GROUPS) {
        sc_cross_group_t *g = &g_cross_groups[g_cross_group_count];
        g->left_down = -1;
        g->left_up = -1;
        g->right_down = -1;
        g->right_up = -1;
        g->left_down_found = 0;
        g->left_up_found = 0;
        g->right_down_found = 0;
        g->right_up_found = 0;
        if (diag_type == SC_DIAG_RIGHT) {
            g->right_down = lower;
            g->right_up = upper;
            g->right_down_found = 1;
            g->right_up_found = 1;
        } else {
            g->left_down = lower;
            g->left_up = upper;
            g->left_down_found = 1;
            g->left_up_found = 1;
        }
        g_cross_group_count++;
    }
}

/*
 * DiagonalCrossRepair —— 斜入整帧处理（封装入口）
 *
 * 流程（与上位机 process 一致）：
 *   1. 判型；无斜入 → 普通 FindCrossTurnPoint() 照常；
 *   2. 斜入帧：保存原始边界/ok → 通用拐点检测（交换前）→
 *      二次扫线交换找新上拐点 → 有效性检查；
 *   3. 无效：恢复原始边界（回退普通十字），g_diag_state=3/4；
 *      有效：合并斜入拐点组，g_diag_state=1/2。
 */
uint8 DiagonalCrossRepair(void)
{
    int16 H = MC_IMAGE_H;
    int16 W = MC_IMAGE_W;
    uint8 zone = 0;
    uint8 type;
    int16 upper;
    int16 lower = -1;
    int16 invalid_code = 0;

    type = DiagonalCrossDetect(g_left_edge, g_right_edge, g_center_line,
                               g_boundary_left, g_boundary_right,
                               H, W, &zone);
    g_diag_zone = zone;
    g_diag_state = SC_DIAG_NONE;

    if (type == SC_DIAG_NONE) {
        FindCrossTurnPoint();
        return 0;
    }

    /* 斜入帧：先保存原始数据，再跑通用拐点检测（交换前，保留原始拐点） */
    diag_save_raw();
    FindCrossTurnPoint();

    upper = DiagonalCrossFindUpperCorner(
        g_left_edge, g_right_edge, g_center_line,
        g_boundary_left, g_boundary_right, H, W, type);

    if (upper > 0) {
        lower = DiagonalCrossFindSharpCorner(
            type == SC_DIAG_RIGHT ? g_right_edge : g_left_edge,
            type == SC_DIAG_RIGHT ? g_boundary_right : g_boundary_left,
            upper, type == SC_DIAG_RIGHT ? 0u : 1u);
    }

    if (DiagonalCrossValidate(
            g_left_edge, g_right_edge, g_center_line,
            g_boundary_left, g_boundary_right,
            g_diag_raw_left_found, g_diag_raw_right_found,
            H, W, type, upper, &invalid_code) != 0) {
        diag_restore_raw();
        g_diag_state = (uint8)(type + 2);   /* 3=左无效 4=右无效 */
        return 0;
    }

    diag_merge_group(type, upper, lower);
    g_diag_state = type;                    /* 1=左有效 2=右有效 */
    return 1;
}
