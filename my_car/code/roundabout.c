/*
 * roundabout.c
 *
 *  Created on: 2026-09-10
 *      Author: LiuRuiKai / Antigravity
 *
 *  三轮智能车环岛识别与补线模块实现
 *  严格复刻上位机 mycar_algorithm.py 与 docs/环岛算法详解.md
 *  1D 原地操作，零大数组缓冲，RAM 占用 < 30 字节
 */

#include "roundabout.h"
#include "config.h"
#include "my_buzzer.h"

// ─────────── 状态3切入行阈值（支持 OLED 与按键实时调节）───────────
int16 g_roundabout_state3_min_y = 47; // 状态3进入条件：上拐点行号下限（默认47）
int16 g_roundabout_state3_max_y = 57; // 状态3进入条件：上拐点行号上限（默认57）

// ─────────── 状态机与拐点私有状态（极低 RAM，全部为标量）───────────
static uint8  s_roundabout_state = ROUNDABOUT_STATE_NONE; // 当前状态 0~8
static uint8  s_roundabout_side  = ROUNDABOUT_SIDE_NONE;  // 环岛侧向 0/1/2

static int16  s_corner_down_y = 0;
static int16  s_corner_down_x = 0;
static int16  s_corner_mid_y  = 0;
static int16  s_corner_mid_x  = 0;
static int16  s_corner_up_y   = 0;
static int16  s_corner_up_x   = 0;

static int16  s_exit_corner_y = 0;
static int16  s_exit_corner_x = 0;

static int16  s_last_corner_y = 0;
static int16  s_last_corner_x = 0;

static int16  s_state_stuck_count = 0; // 防卡死超时计数器

// 重扫所得环岛最长白列
static int16  s_rescan_left_max_col  = -1;
static int16  s_rescan_right_max_col = -1;

// ─────────── 数学与通用工具函数 ───────────

static int16 clamp_col(int16 val, uint16 width)
{
    if (val < 0) return 0;
    if (val >= (int16)width) return (int16)(width - 1);
    return val;
}

static int16 min_i16(int16 a, int16 b)
{
    return a < b ? a : b;
}

static int16 max_i16(int16 a, int16 b)
{
    return a > b ? a : b;
}

/** 边线方差：连续行差值平方和（衡量抖动程度） */
static uint32 calc_fangcha(const int16 *edge, int16 start, int16 end)
{
    uint32 total = 0;
    if (start < 0) start = 0;
    for (int16 i = start + 1; i < end; i++)
    {
        int32 diff = (int32)edge[i] - (int32)edge[i - 1];
        total += (uint32)(diff * diff);
    }
    return total;
}

/** 四点最小二乘拟合 x = slope * y + intercept */
static uint8 fit_four_points(
    const int16 *edge,
    int16 y1, int16 y2, int16 y3, int16 y4,
    float *slope, float *intercept)
{
    float ys[4] = {(float)y1, (float)y2, (float)y3, (float)y4};
    float xs[4] = {(float)edge[y1], (float)edge[y2], (float)edge[y3], (float)edge[y4]};

    float sy  = ys[0] + ys[1] + ys[2] + ys[3];
    float sx  = xs[0] + xs[1] + xs[2] + xs[3];
    float syy = ys[0]*ys[0] + ys[1]*ys[1] + ys[2]*ys[2] + ys[3]*ys[3];
    float syx = ys[0]*xs[0] + ys[1]*xs[1] + ys[2]*xs[2] + ys[3]*xs[3];

    float denom = 4.0f * syy - sy * sy;
    if (denom >= -0.01f && denom <= 0.01f)
    {
        *slope = 0.0f;
        *intercept = 0.0f;
        return 0;
    }

    *slope = (4.0f * syx - sy * sx) / denom;
    *intercept = (sx - (*slope) * sy) / 4.0f;
    return 1;
}

/** 多点最小二乘拟合 x = slope * y + intercept */
static uint8 fit_edge_points(
    const int16 *edge,
    const int16 *rows,
    int16 count,
    float *slope, float *intercept)
{
    if (count < 2) return 0;
    float n = (float)count;
    float sy = 0.0f, sx = 0.0f, syy = 0.0f, syx = 0.0f;

    for (int16 k = 0; k < count; k++)
    {
        float y = (float)rows[k];
        float x = (float)edge[rows[k]];
        sy  += y;
        sx  += x;
        syy += y * y;
        syx += y * x;
    }

    float denom = n * syy - sy * sy;
    if (denom >= -0.01f && denom <= 0.01f) return 0;

    *slope = (n * syx - sy * sx) / denom;
    *intercept = (sx - (*slope) * sy) / n;
    return 1;
}

/** 单侧边界补线写入并越界夹紧 */
static void repair_edge(
    int16 *edge,
    int16 start, int16 end,
    float slope, float intercept,
    uint16 width, uint8 is_left)
{
    int16 lost_val = is_left ? (int16)(width - 1) : 0;
    for (int16 r = start; r < end; r++)
    {
        int16 val = (int16)(slope * (float)r + intercept + (slope >= 0 ? 0.5f : -0.5f));
        if (val < 0 || val >= (int16)width)
        {
            val = lost_val;
        }
        edge[r] = val;
    }
}

// ─────────── 拐点检测函数（严格复刻上位机）───────────

/** 从底部往上扫，找第一个下拐点（向外跳变 > 3 + 后2行稳定 < 4） */
static uint8 find_roundabout_down_corner(
    const int16 *e_side, const uint8 *v_side,
    uint16 h, uint16 w, uint8 side,
    int16 *down_y, int16 *down_x)
{
    int16 max_r = min_i16(h, 40);
    if (max_r > 69) max_r = 69;

    for (int16 i = 1; i < max_r; i++)
    {
        if (!v_side[i - 1] || e_side[i - 1] == 0 || e_side[i - 1] == (int16)(w - 1))
            continue;

        int16 delta;
        if (side == ROUNDABOUT_SIDE_RIGHT)
            delta = e_side[i - 1] - e_side[i];
        else
            delta = e_side[i] - e_side[i - 1];

        if (delta > ROUNDABOUT_JUMP_TH)
        {
            int16 i1 = (i + 1 < (int16)h) ? (i + 1) : (int16)(h - 1);
            int16 i2 = (i + 2 < (int16)h) ? (i + 2) : (int16)(h - 1);
            int16 d1 = e_side[i1] - e_side[i];   if (d1 < 0) d1 = -d1;
            int16 d2 = e_side[i2] - e_side[i1];  if (d2 < 0) d2 = -d2;

            if (d1 < ROUNDABOUT_STABLE_TH && d2 < ROUNDABOUT_STABLE_TH)
            {
                *down_y = i - 1;
                *down_x = e_side[i - 1];
                return 1;
            }
        }
    }
    return 0;
}

/** 从顶部往下扫，找第一个上拐点（向内跳变 > 3 + 后1行稳定 < 4） */
static uint8 find_roundabout_up_corner(
    const int16 *e_side, const uint8 *v_side,
    uint16 h, uint16 w, uint8 side,
    int16 *up_y, int16 *up_x)
{
    for (int16 i = (int16)h - 2; i > 0; i--)
    {
        if (!v_side[i] || e_side[i] == 0 || e_side[i] == (int16)(w - 1))
            continue;

        int16 delta;
        if (side == ROUNDABOUT_SIDE_RIGHT)
            delta = e_side[i] - e_side[i - 1];
        else
            delta = e_side[i - 1] - e_side[i];

        if (delta > ROUNDABOUT_JUMP_TH)
        {
            int16 i1 = (i + 1 < (int16)h) ? (i + 1) : (int16)(h - 1);
            int16 d1 = e_side[i1] - e_side[i];   if (d1 < 0) d1 = -d1;

            if (d1 < ROUNDABOUT_STABLE_TH)
            {
                *up_y = i;
                *up_x = e_side[i];
                return 1;
            }
        }
    }
    return 0;
}

/** 从上拐点往下扫，找中拐点（以候选点为脊，上下各累计3个向外行，跳过delta=0） */
static uint8 find_roundabout_mid_corner(
    const int16 *e_side, int16 up_y,
    uint16 h, uint8 side,
    int16 *mid_y, int16 *mid_x)
{
    int16 n = ROUNDABOUT_MID_OUTWARD_ROWS;
    int16 max_span = 11;

    for (int16 i = up_y - 1; i > n + 1; i--)
    {
        // 向上（远车端）：凑 n 个向外行
        int16 up_ok = 0;
        uint8 up_valid = 1;
        int16 up_end = min_i16(i + max_span, (int16)h - 1);
        for (int16 j = i; j < up_end; j++)
        {
            int16 delta = e_side[j + 1] - e_side[j];
            if (delta == 0) continue; // 相等跳过不打断
            if (side == ROUNDABOUT_SIDE_RIGHT)
            {
                if (delta > 0) { up_valid = 0; break; } // 右环岛向外列数减小，增大则否决
            }
            else
            {
                if (delta < 0) { up_valid = 0; break; } // 左环岛向外列数增大，减小则否决
            }
            up_ok++;
            if (up_ok >= n) break;
        }
        if (!up_valid || up_ok < n) continue;

        // 向下（近车端）：凑 n 个向外行
        int16 down_ok = 0;
        uint8 down_valid = 1;
        int16 down_end = max_i16(i - max_span, 1);
        for (int16 j = i; j >= down_end; j--)
        {
            int16 delta = e_side[j - 1] - e_side[j];
            if (delta == 0) continue;
            if (side == ROUNDABOUT_SIDE_RIGHT)
            {
                if (delta > 0) { down_valid = 0; break; }
            }
            else
            {
                if (delta < 0) { down_valid = 0; break; }
            }
            down_ok++;
            if (down_ok >= n) break;
        }
        if (!down_valid || down_ok < n) continue;

        // 列距检查
        int16 dist = e_side[i] - e_side[up_y];
        if (dist < 0) dist = -dist;
        if (dist <= ROUNDABOUT_MID_COL_DIST)
        {
            *mid_y = i;
            *mid_x = e_side[i];
            return 1;
        }
    }
    return 0;
}

/** 从底部第0行往上扫，找"出环拐点"（状态4/5，沿对侧原始边界扫） */
static uint8 find_roundabout_exit_corner(
    const int16 *opp_raw, const uint8 *opp_ok,
    uint16 h, uint16 w, int16 opp_lost, uint8 side,
    int16 *exit_y, int16 *exit_x)
{
    int16 n = ROUNDABOUT_MID_OUTWARD_ROWS;
    int16 max_span = 11;

    for (int16 i = 1; i < (int16)h; i++)
    {
        if (!opp_ok[i] || opp_raw[i] == opp_lost) continue;

        int16 up_ok = 0;
        uint8 up_valid = 1;
        int16 up_end = min_i16(i + max_span, (int16)h - 1);
        for (int16 j = i; j < up_end; j++)
        {
            int16 delta = opp_raw[j + 1] - opp_raw[j];
            if (delta == 0) continue;
            if (side == ROUNDABOUT_SIDE_RIGHT)
            {
                if (delta < 0) { up_valid = 0; break; } // 右环岛对侧向外为列数增大，减小则否决
            }
            else
            {
                if (delta > 0) { up_valid = 0; break; } // 左环岛对侧向外为列数减小，增大则否决
            }
            up_ok++;
            if (up_ok >= n) break;
        }
        if (!up_valid || up_ok < n) continue;

        int16 down_ok = 0;
        uint8 down_valid = 1;
        int16 down_end = max_i16(i - max_span, 1);
        for (int16 j = i; j >= down_end; j--)
        {
            int16 delta = opp_raw[j - 1] - opp_raw[j];
            if (delta == 0) continue;
            if (side == ROUNDABOUT_SIDE_RIGHT)
            {
                if (delta < 0) { down_valid = 0; break; }
            }
            else
            {
                if (delta > 0) { down_valid = 0; break; }
            }
            down_ok++;
            if (down_ok >= n) break;
        }
        if (down_valid && down_ok >= n)
        {
            *exit_y = i;
            *exit_x = opp_raw[i];
            return 1;
        }
    }
    return 0;
}

/** 首次入口扫描：扫拐点并确定状态1还是2 */
static uint8 scan_roundabout_entry_corners(
    const int16 *e_side, const uint8 *v_side,
    uint16 h, uint16 w, uint8 side, int16 lost_side,
    uint8 *found_down, uint8 *found_mid, uint8 *found_up)
{
    s_corner_down_y = 0; s_corner_down_x = 0;
    s_corner_mid_y  = 0; s_corner_mid_x  = 0;
    s_corner_up_y   = 0; s_corner_up_x   = 0;

    int16 bottom_lost = 0;
    int16 limit25 = min_i16(25, (int16)h);
    for (int16 i = 0; i < limit25; i++)
    {
        if (e_side[i] == lost_side) bottom_lost++;
    }

    *found_up = find_roundabout_up_corner(e_side, v_side, h, w, side, &s_corner_up_y, &s_corner_up_x);

    *found_down = 0;
    if (bottom_lost <= ROUNDABOUT_BOTTOM_LOST_TH)
    {
        *found_down = find_roundabout_down_corner(e_side, v_side, h, w, side, &s_corner_down_y, &s_corner_down_x);
    }

    *found_mid = 0;
    if (*found_up)
    {
        *found_mid = find_roundabout_mid_corner(e_side, s_corner_up_y, h, side, &s_corner_mid_y, &s_corner_mid_x);
    }

    return (*found_up);
}

// ─────────── 环岛内重扫与归线（零大数组，直扫原图缓存）───────────

/** 统计图像某列自 row 0 向上的连续白点数 */
static int16 get_col_white_count(const uint8 *image, uint16 width, uint16 height, uint8 thresh, int16 col)
{
    int16 cnt = 0;
    for (int16 r = 0; r < (int16)height; r++)
    {
        if (image[r * width + col] > thresh) cnt++;
        else break;
    }
    return cnt;
}

/** 状态3/4专用：上拐点以上用环岛最长白列重扫边界 */
static void rescan_above_up_corner(
    const uint8 *image, uint16 w, uint16 h, uint8 thresh,
    int16 up_y, int16 up_x, uint8 side,
    int16 *car_left, int16 *car_right, int16 *car_center)
{
    if (up_y <= 0) return;

    int16 col_lo, col_hi;
    if (side == ROUNDABOUT_SIDE_RIGHT)
    {
        col_lo = 0;
        col_hi = up_x - 1; // 排除上拐点列
    }
    else
    {
        col_lo = up_x + 1;
        col_hi = (int16)w - 1;
    }
    if (col_lo > col_hi) return;

    // 零数组查找区间内最长白列
    int16 left_max_col = -1, left_max_cnt = -1;
    int16 right_max_col = -1, right_max_cnt = -1;

    for (int16 col = col_hi; col >= col_lo; col--) // 大列号优先
    {
        int16 cnt = get_col_white_count(image, w, h, thresh, col);
        if (cnt > left_max_cnt)
        {
            left_max_cnt = cnt;
            left_max_col = col;
        }
    }
    for (int16 col = col_lo; col <= col_hi; col++) // 小列号优先
    {
        int16 cnt = get_col_white_count(image, w, h, thresh, col);
        if (cnt > right_max_cnt)
        {
            right_max_cnt = cnt;
            right_max_col = col;
        }
    }
    if (left_max_col < 0 || right_max_col < 0) return;

    s_rescan_left_max_col = left_max_col;
    s_rescan_right_max_col = right_max_col;

    // 上拐点以上重搜左右边界
    for (int16 row = up_y; row < (int16)h; row++)
    {
        int16 lv = (int16)w - 1;
        int16 rv = 0;
        for (int16 col = left_max_col; col < (int16)w - 1; col++)
        {
            if (image[row * w + col] > thresh && image[row * w + col + 1] <= thresh)
            {
                lv = col;
                break;
            }
        }
        for (int16 col = right_max_col; col > 0; col--)
        {
            if (image[row * w + col] > thresh && image[row * w + col - 1] <= thresh)
            {
                rv = col;
                break;
            }
        }
        car_left[row] = lv;
        car_right[row] = rv;
        car_center[row] = (lv + rv) / 2;
    }
}

/** 环岛归线：顶部保持固定边界到顶，防止弯道边界断裂 */
static void roundabout_return_line(
    const uint8 *image, uint16 w, uint16 h, uint8 thresh, uint8 side,
    int16 *car_left, int16 *car_right, int16 *car_center,
    int16 left_max_col, int16 right_max_col)
{
    int16 L = -1, R = -1;
    if (s_corner_up_y > 0)
    {
        L = s_rescan_left_max_col;
        R = s_rescan_right_max_col;
        if (L < 0 || R < 0)
        {
            L = left_max_col;
            R = right_max_col;
        }
    }
    else
    {
        L = left_max_col;
        R = right_max_col;
    }
    if (L < 0 || R < 0) return;

    int16 lh = get_col_white_count(image, w, h, thresh, L);
    int16 rh = get_col_white_count(image, w, h, thresh, R);

    // 左侧固定边界
    int16 lv = L;
    int16 lh_start = lh;
    if (lh >= 1)
    {
        int16 ref_row = lh - 1;
        for (int16 c = L; c < (int16)w - 1; c++)
        {
            if (image[ref_row * w + c] > thresh && image[ref_row * w + c + 1] <= thresh)
            {
                lv = c;
                break;
            }
        }
    }

    // 右侧固定边界
    int16 rv = R;
    int16 rh_start = rh;
    if (rh >= 1)
    {
        int16 ref_row = rh - 1;
        for (int16 c = R; c > 0; c--)
        {
            if (image[ref_row * w + c] > thresh && image[ref_row * w + c - 1] <= thresh)
            {
                rv = c;
                break;
            }
        }
    }

    for (int16 row = 0; row < (int16)h; row++)
    {
        uint8 written = 0;
        if (lv >= 0 && row >= lh_start)
        {
            car_left[row] = lv;
            written = 1;
        }
        if (rv >= 0 && row >= rh_start)
        {
            car_right[row] = rv;
            written = 1;
        }
        if (written)
        {
            car_center[row] = (car_left[row] + car_right[row]) / 2;
        }
    }
}

// ─────────── 状态机具体状态处理函数 ───────────

/** 状态2补线：中+上拐点拟合直线拉线到底部 row 0 */
static void state2_handle_mid_up(
    int16 *e_side, int16 lost_side,
    uint16 h, uint16 w, uint8 is_left)
{
    float slope, intercept;
    if (fit_four_points(e_side, s_corner_mid_y - 1, s_corner_mid_y,
                        s_corner_up_y, s_corner_up_y + 1,
                        &slope, &intercept))
    {
        int16 end = min_i16(s_corner_up_y, (int16)h);
        for (int16 row = end - 1; row >= 0; row--)
        {
            int16 val = (int16)(slope * (float)row + intercept + (slope >= 0 ? 0.5f : -0.5f));
            if (val < 0 || val >= (int16)w)
            {
                val = lost_side;
            }
            e_side[row] = val;
        }
    }
}

/** 状态3：拉线入环（对侧单侧两点连线） */
static void hd_state3(
    int16 *car_center, int16 b, uint16 h, uint16 w,
    int16 *repair_target, uint8 repair_is_left,
    const int16 *car_left, const int16 *car_right)
{
    if (s_corner_up_y > 0)
    {
        s_last_corner_x = s_corner_up_x;
        s_last_corner_y = s_corner_up_y;
        int16 base_x = repair_target[0];
        float slope = ((float)(s_corner_up_x - base_x)) / (float)s_corner_up_y;
        float intercept = (float)base_x;

        repair_edge(repair_target, 0, s_corner_up_y, slope, intercept, w, repair_is_left);

        for (int16 r = 0; r < s_corner_up_y; r++)
        {
            car_center[r] = (car_left[r] + car_right[r]) / 2;
        }

        // 远端中线填充
        if (s_corner_up_y > 25)
        {
            int16 fill_val = car_center[s_corner_up_y - 1];
            int16 end_fill = min_i16(69, (int16)h);
            for (int16 i = s_corner_up_y; i < end_fill; i++)
            {
                car_center[i] = fill_val;
            }
        }
        else
        {
            int16 end_fill = min_i16(70, (int16)h);
            for (int16 i = b; i < end_fill; i++)
            {
                car_center[i] = (int16)w - 4;
            }
        }
    }
    else if (s_corner_up_y == 0 && s_last_corner_y != 0)
    {
        if (s_roundabout_state == ROUNDABOUT_STATE_3)
        {
            int16 base_x = repair_target[0];
            float slope = ((float)(s_last_corner_x - base_x)) / (float)s_last_corner_y;
            float intercept = (float)base_x;

            repair_edge(repair_target, 0, s_last_corner_y, slope, intercept, w, repair_is_left);

            int16 end_fill = min_i16(69, (int16)h);
            for (int16 i = s_last_corner_y; i < end_fill; i++)
            {
                car_center[i] = car_center[s_last_corner_y - 1];
            }
            int16 end_rep = min_i16(s_last_corner_y, min_i16(b, (int16)h));
            for (int16 r = 0; r < end_rep; r++)
            {
                car_center[r] = (car_left[r] + car_right[r]) / 2;
            }
        }
    }
}

/** 状态5：拉线出环 */
static void hd_state5(
    const int16 *e_side, int16 *car_center,
    const int16 *opp_raw, const uint8 *opp_ok, int16 opp_lost,
    int16 *opp_car, uint16 h, uint16 w)
{
    if (s_exit_corner_y <= 0) return;
    int16 ex = s_exit_corner_y;

    // 收集拐点及其下方 3 个非丢线且 delta!=0 的有效点
    int16 rows[4];
    rows[0] = ex;
    int16 row_cnt = 1;
    int16 prev_col = opp_raw[ex];
    int16 down_r = ex - 1;

    while (down_r >= 0 && row_cnt < 4)
    {
        if (opp_ok[down_r] && opp_raw[down_r] != opp_lost)
        {
            if (opp_raw[down_r] != prev_col)
            {
                rows[row_cnt++] = down_r;
                prev_col = opp_raw[down_r];
            }
        }
        down_r--;
    }
    if (row_cnt < 4) return;

    float slope, intercept;
    if (!fit_edge_points(opp_raw, rows, 4, &slope, &intercept)) return;

    // 斜率系数放大，绕出环拐点旋转
    slope = slope * ROUNDABOUT_EXIT_SLOPE_COEFF;
    intercept = (float)s_exit_corner_x - slope * (float)s_exit_corner_y;

    for (int16 r = ex + 1; r < (int16)h; r++)
    {
        int16 val = (int16)(slope * (float)r + intercept + (slope >= 0 ? 0.5f : -0.5f));
        val = clamp_col(val, w);
        opp_car[r] = val;
        car_center[r] = (opp_car[r] + e_side[r]) / 2;
    }
}

/** 状态6：直道摆正 */
static void hd_state6(
    const int16 *e_side, int16 *car_center, int16 lost_side,
    const int16 *opp_raw, const uint8 *opp_ok, int16 opp_lost,
    int16 *opp_car, int16 opp_max, uint16 h, uint16 w)
{
    int16 cnt = 0;
    int16 limit = min_i16(opp_max, (int16)h);
    for (int16 i = 0; i < limit; i++)
    {
        if (e_side[i] != lost_side) cnt++;
    }

    uint32 fangcha = 0;
    if (opp_max > 10)
    {
        int16 fc_end = opp_max - 10;
        if (fc_end > (int16)h) fc_end = (int16)h;
        fangcha = calc_fangcha(e_side, 0, fc_end);
    }

    // 找行数最高有效点
    int16 row_top = -1;
    for (int16 i = min_i16(opp_max, (int16)h) - 1; i >= 0; i--)
    {
        if (opp_ok[i] == 1 && opp_raw[i] != opp_lost)
        {
            row_top = i;
            break;
        }
    }

    if (row_top > 0)
    {
        float x0 = (float)opp_raw[0];
        float x1 = (float)opp_raw[row_top];
        float slope = (x1 - x0) / (float)row_top;
        float intercept = x0;

        for (int16 r = 0; r <= row_top; r++)
        {
            int16 val = (int16)(slope * (float)r + intercept + (slope >= 0 ? 0.5f : -0.5f));
            opp_car[r] = clamp_col(val, w);
            car_center[r] = (opp_car[r] + e_side[r]) / 2;
        }
    }

    // 状态 6 -> 7 判定
    if (opp_max > 10)
    {
        if (fangcha < 350 && cnt >= 15)
        {
            s_roundabout_state = ROUNDABOUT_STATE_7;
        }
        else
        {
            s_roundabout_state = ROUNDABOUT_STATE_6;
        }
    }
}

/** 状态7：拉线直行 */
static void hd_state7(
    int16 *e_side, const uint8 *v_side, int16 lost_side,
    uint16 h, uint16 w, uint8 side,
    int16 *car_left, int16 *car_right, int16 *car_center)
{
    int16 corner_y = 0, corner_x = 0;
    find_roundabout_up_corner(e_side, v_side, h, w, side, &corner_y, &corner_x);

    // 退出到状态8判定
    int16 near_valid = 0;
    int16 limit50 = min_i16(50, (int16)h);
    for (int16 i = 0; i < limit50; i++)
    {
        if (e_side[i] != lost_side) near_valid++;
    }

    if (near_valid > 40 && e_side[22] != lost_side && corner_y == 0)
    {
        s_roundabout_state = ROUNDABOUT_STATE_8;
        return;
    }

    if (corner_y > 0)
    {
        int16 rows[4];
        rows[0] = corner_y;
        int16 row_cnt = 1;
        int16 up_r = corner_y + 1;

        while (up_r < (int16)h && row_cnt < 4)
        {
            if (v_side[up_r] && e_side[up_r] != lost_side)
            {
                if (row_cnt == 1 || e_side[up_r] != e_side[rows[row_cnt - 1]])
                {
                    rows[row_cnt++] = up_r;
                }
            }
            up_r++;
        }

        if (row_cnt >= 2)
        {
            float slope = 0.0f, intercept = (float)e_side[corner_y];
            fit_edge_points(e_side, rows, row_cnt, &slope, &intercept);

            int16 end_rep = min_i16(corner_y + 1, (int16)h);
            repair_edge(e_side, 0, end_rep, slope, intercept, w, (side == ROUNDABOUT_SIDE_LEFT));

            for (int16 r = 0; r < end_rep; r++)
            {
                car_center[r] = (car_left[r] + car_right[r]) / 2;
            }
        }
        s_last_corner_y = corner_y;
    }
    s_roundabout_state = ROUNDABOUT_STATE_7;
}

// ─────────── 外部接口实现 ───────────

void Roundabout_Init(void)
{
    Roundabout_Reset();
}

void Roundabout_Reset(void)
{
    s_roundabout_state = ROUNDABOUT_STATE_NONE;
    s_roundabout_side  = ROUNDABOUT_SIDE_NONE;
    s_corner_down_y = 0; s_corner_down_x = 0;
    s_corner_mid_y  = 0; s_corner_mid_x  = 0;
    s_corner_up_y   = 0; s_corner_up_x   = 0;
    s_exit_corner_y = 0; s_exit_corner_x = 0;
    s_last_corner_y = 0; s_last_corner_x = 0;
    s_state_stuck_count = 0;
    s_rescan_left_max_col = -1;
    s_rescan_right_max_col = -1;
}

uint8 Roundabout_IsActive(void)
{
    return (s_roundabout_state >= ROUNDABOUT_STATE_1 && s_roundabout_state <= ROUNDABOUT_STATE_7);
}

uint8 Roundabout_GetState(void)
{
    return s_roundabout_state;
}

uint8 Roundabout_GetSide(void)
{
    return s_roundabout_side;
}

int16 Roundabout_GetCornerDownY(void) { return s_corner_down_y; }
int16 Roundabout_GetCornerMidY(void)  { return s_corner_mid_y; }
int16 Roundabout_GetCornerUpY(void)   { return s_corner_up_y; }
int16 Roundabout_GetExitCornerY(void) { return s_exit_corner_y; }

uint8 Roundabout_Process(
    const uint8 *image,
    uint16 width,
    uint16 height,
    uint8 thresh,
    int16 *car_left,
    int16 *car_right,
    int16 *car_center,
    const uint8 *left_ok,
    const uint8 *right_ok,
    int16 left_max_count,
    int16 right_max_count,
    int16 left_max_col,
    int16 right_max_col)
{
    int16 b = min_i16(left_max_count, right_max_count);
    uint8 prev_state = s_roundabout_state;

    // 1) 统计左右原始边界丢线行数（在最长白列范围内）
    int16 left_lost_rows = 0;
    int16 left_limit = min_i16(left_max_count, (int16)height);
    for (int16 i = 0; i < left_limit; i++)
    {
        if (car_left[i] == (int16)(width - 1)) left_lost_rows++;
    }

    int16 right_lost_rows = 0;
    int16 right_limit = min_i16(right_max_count, (int16)height);
    for (int16 i = 0; i < right_limit; i++)
    {
        if (car_right[i] == 0) right_lost_rows++;
    }

    // 2) 状态0前置条件检测（左右各自独立，方差对比）
    if (s_roundabout_state == ROUNDABOUT_STATE_NONE && s_roundabout_side == ROUNDABOUT_SIDE_NONE)
    {
        uint32 left_fangcha  = calc_fangcha(car_left, 0, left_limit);
        uint32 right_fangcha = calc_fangcha(car_right, 0, right_limit);

        uint8 left_trigger  = (left_lost_rows >= ROUNDABOUT_LOST_TH && left_fangcha > 1000 && right_fangcha < 300);
        uint8 right_trigger = (right_lost_rows >= ROUNDABOUT_LOST_TH && right_fangcha > 1000 && left_fangcha < 300);

        if (left_trigger && !right_trigger)
        {
            s_roundabout_side = ROUNDABOUT_SIDE_LEFT;
        }
        else if (right_trigger && !left_trigger)
        {
            s_roundabout_side = ROUNDABOUT_SIDE_RIGHT;
        }
        else
        {
            return 0; // 未满足前置门票
        }
    }

    // 3) 确定环岛侧指针与对侧指针
    int16 *e_side;
    const uint8 *v_side;
    int16 lost_side;
    int16 *opp_car;
    const uint8 *opp_ok;
    int16 opp_lost;
    int16 opp_max;
    uint8 repair_is_left; // 对侧补线是否为左边界

    if (s_roundabout_side == ROUNDABOUT_SIDE_RIGHT)
    {
        e_side = car_right;
        v_side = right_ok;
        lost_side = 0;

        opp_car = car_left;
        opp_ok = left_ok;
        opp_lost = (int16)(width - 1);
        opp_max = left_max_count;
        repair_is_left = 1; // 右环岛补左边界
    }
    else
    {
        e_side = car_left;
        v_side = left_ok;
        lost_side = (int16)(width - 1);

        opp_car = car_right;
        opp_ok = right_ok;
        opp_lost = 0;
        opp_max = right_max_count;
        repair_is_left = 0; // 左环岛补右边界
    }

    // 4) 入口初次扫描（首次进环岛由拐点决定状态1或2）
    if (s_roundabout_state == ROUNDABOUT_STATE_NONE && s_roundabout_side != ROUNDABOUT_SIDE_NONE)
    {
        uint8 f_down = 0, f_mid = 0, f_up = 0;
        scan_roundabout_entry_corners(e_side, v_side, height, width, s_roundabout_side, lost_side,
                                      &f_down, &f_mid, &f_up);

        int16 bottom_lost = 0;
        int16 limit25 = min_i16(25, (int16)height);
        for (int16 i = 0; i < limit25; i++)
        {
            if (e_side[i] == lost_side) bottom_lost++;
        }

        if (f_down && f_mid && f_up && bottom_lost <= ROUNDABOUT_BOTTOM_LOST_TH)
        {
            s_roundabout_state = ROUNDABOUT_STATE_1;
        }
        else if (f_mid && f_up && bottom_lost > ROUNDABOUT_BOTTOM_LOST_TH)
        {
            s_roundabout_state = ROUNDABOUT_STATE_2;
        }
        else
        {
            // 拐点不足 → 不是环岛，退出
            s_roundabout_side = ROUNDABOUT_SIDE_NONE;
            return 0;
        }
    }

    // 5) 状态1：下+中+上三拐点齐全
    if (s_roundabout_state == ROUNDABOUT_STATE_1)
    {
        uint8 f_down = 0, f_mid = 0, f_up = 0;
        scan_roundabout_entry_corners(e_side, v_side, height, width, s_roundabout_side, lost_side,
                                      &f_down, &f_mid, &f_up);

        if (f_down && f_mid && f_up)
        {
            float slope1, intercept1;
            if (fit_four_points(e_side, s_corner_down_y - 1, s_corner_down_y,
                                s_corner_mid_y - 1, s_corner_mid_y,
                                &slope1, &intercept1))
            {
                repair_edge(e_side, s_corner_down_y - 1, s_corner_mid_y,
                            slope1, intercept1, width, (s_roundabout_side == ROUNDABOUT_SIDE_LEFT));
            }

            float slope2, intercept2;
            if (fit_four_points(e_side, s_corner_mid_y - 1, s_corner_mid_y,
                                s_corner_up_y, s_corner_up_y + 1,
                                &slope2, &intercept2))
            {
                repair_edge(e_side, s_corner_mid_y, s_corner_up_y,
                            slope2, intercept2, width, (s_roundabout_side == ROUNDABOUT_SIDE_LEFT));
            }

            for (int16 r = s_corner_down_y - 1; r < s_corner_up_y; r++)
            {
                car_center[r] = (car_left[r] + car_right[r]) / 2;
            }
        }
        else
        {
            // 下拐点缺失或底部丢线超标 → 降级为状态2
            s_roundabout_state = ROUNDABOUT_STATE_2;
        }
    }

    // 6) 状态2：只有中+上两拐点
    if (s_roundabout_state == ROUNDABOUT_STATE_2)
    {
        uint8 f_down = 0, f_mid = 0, f_up = 0;
        scan_roundabout_entry_corners(e_side, v_side, height, width, s_roundabout_side, lost_side,
                                      &f_down, &f_mid, &f_up);

        if (s_corner_mid_y > 0 && s_corner_up_y > 0)
        {
            state2_handle_mid_up(e_side, lost_side, height, width, (s_roundabout_side == ROUNDABOUT_SIDE_LEFT));
            for (int16 r = 0; r < s_corner_up_y; r++)
            {
                car_center[r] = (car_left[r] + car_right[r]) / 2;
            }
        }
    }

    // 7) 状态3判断与处理：拉线入环
    uint8 state3_enter = (s_roundabout_state == ROUNDABOUT_STATE_3) ||
                         (s_roundabout_state == ROUNDABOUT_STATE_2 &&
                          s_corner_up_y >= g_roundabout_state3_min_y &&
                          s_corner_up_y <= g_roundabout_state3_max_y);

    if (state3_enter || s_roundabout_state == ROUNDABOUT_STATE_4)
    {
        // 状态3/4：环岛侧保持原始扫线，不在此侧补线；仅对侧补线
        s_rescan_left_max_col = -1;
        s_rescan_right_max_col = -1;

        // 重新单独找上拐点
        s_corner_up_y = 0; s_corner_up_x = 0;
        find_roundabout_up_corner(e_side, v_side, height, width, s_roundabout_side, &s_corner_up_y, &s_corner_up_x);

        hd_state3(car_center, b, height, width, opp_car, repair_is_left, car_left, car_right);

        if (s_corner_up_y > 0)
        {
            rescan_above_up_corner(image, width, height, thresh, s_corner_up_y, s_corner_up_x, s_roundabout_side,
                                   car_left, car_right, car_center);
            roundabout_return_line(image, width, height, thresh, s_roundabout_side,
                                   car_left, car_right, car_center, left_max_col, right_max_col);
        }
        else if (s_roundabout_state == ROUNDABOUT_STATE_4)
        {
            roundabout_return_line(image, width, height, thresh, s_roundabout_side,
                                   car_left, car_right, car_center, left_max_col, right_max_col);
        }

        if (s_roundabout_state != ROUNDABOUT_STATE_4)
        {
            if (s_roundabout_state != ROUNDABOUT_STATE_3)
            {
                buzzer_beep_ms(150); // 首次识别进入拉线入环（状态3）响一声提示
            }
            s_roundabout_state = ROUNDABOUT_STATE_3;
        }
    }

    // 8) 状态4：环岛内转弯（满足底部25行丢线>20且上拐点在0~35行即锁死状态4）
    int16 lost_bottom25 = 0;
    int16 limit25 = min_i16(25, (int16)height);
    for (int16 i = 0; i < limit25; i++)
    {
        if (e_side[i] == lost_side) lost_bottom25++;
    }

    uint8 state4_enter = (s_roundabout_state == ROUNDABOUT_STATE_3 &&
                          s_corner_up_y > 0 && s_corner_up_y <= 35);
                          /* && lost_bottom25 > 20 */ // 暂时注释

    if (state4_enter || s_roundabout_state == ROUNDABOUT_STATE_4)
    {
        s_roundabout_state = ROUNDABOUT_STATE_4;
    }

    // 9) 状态5：拉线出环
    s_exit_corner_y = 0; s_exit_corner_x = 0;
    uint8 exit_found = 0;
    if ((s_roundabout_state == ROUNDABOUT_STATE_4 || s_roundabout_state == ROUNDABOUT_STATE_5) && s_corner_up_y == 0)
    {
        exit_found = find_roundabout_exit_corner(opp_car, opp_ok, height, width, opp_lost, s_roundabout_side,
                                                 &s_exit_corner_y, &s_exit_corner_x);
    }

    uint8 state5_enter = (s_roundabout_state == ROUNDABOUT_STATE_4 && exit_found);
    if (state5_enter || s_roundabout_state == ROUNDABOUT_STATE_5)
    {
        hd_state5(e_side, car_center, opp_car, opp_ok, opp_lost, opp_car, height, width);
        s_roundabout_state = ROUNDABOUT_STATE_5;

        // 出环拐点消失则进入状态6
        if (s_exit_corner_y == 0)
        {
            s_roundabout_state = ROUNDABOUT_STATE_6;
        }
        s_last_corner_y = s_exit_corner_y;
    }

    // 10) 状态6/7：直道拉线摆正与拉线直行
    if (s_roundabout_state == ROUNDABOUT_STATE_6 || s_roundabout_state == ROUNDABOUT_STATE_7)
    {
        if (s_roundabout_state == ROUNDABOUT_STATE_7)
        {
            hd_state7(e_side, v_side, lost_side, height, width, s_roundabout_side,
                      car_left, car_right, car_center);
        }
        else
        {
            hd_state6(e_side, car_center, lost_side, opp_car, opp_ok, opp_lost, opp_car, opp_max, height, width);
        }
    }

    // 11) 状态8：退出
    if (s_roundabout_state == ROUNDABOUT_STATE_8)
    {
        Roundabout_Reset();
        return 0;
    }

    // 12) 状态间清理（仅状态2/3/5保留上次拐点）
    if (s_roundabout_state != ROUNDABOUT_STATE_2 &&
        s_roundabout_state != ROUNDABOUT_STATE_3 &&
        s_roundabout_state != ROUNDABOUT_STATE_5)
    {
        s_last_corner_x = 0;
        s_last_corner_y = 0;
    }

    // 13) 超时安全保护
    if (s_roundabout_state >= ROUNDABOUT_STATE_1 && s_roundabout_state <= ROUNDABOUT_STATE_7)
    {
        if (s_roundabout_state != prev_state)
            s_state_stuck_count = 1;
        else
            s_state_stuck_count++;

        // 状态1/2停留超30帧且方差低 → 退出
        if ((s_roundabout_state == ROUNDABOUT_STATE_1 || s_roundabout_state == ROUNDABOUT_STATE_2) &&
            s_state_stuck_count > 30 &&
            calc_fangcha(e_side, 0, min_i16(50, (int16)height)) < 200)
        {
            Roundabout_Reset();
            return 0;
        }
        // 任何状态停留超200帧 → 强制退出
        else if (s_state_stuck_count > 200)
        {
            Roundabout_Reset();
            return 0;
        }
    }
    else
    {
        s_state_stuck_count = 0;
    }

    return Roundabout_IsActive();
}
