/*
 * General_algorithm.c
 *
 * 通用算法模块：
 *   - 3×3 均值滤波
 *   - 大津法
 *   - 最长白列边界搜索
 *   - 最小二乘直线拟合
 *   - 位置式 PD
 *
 * 位置式 PD：
 *   P = Kp * error
 *   D = Kd * (error - last_error)，并对 D 项做一阶低通滤波
 *   output = limit(P + D)
 */

#include "General_algorithm.h"

/**
 * @brief  3×3 均值滤波
 * @param  source 原始灰度图指针，按“行优先”连续存放
 * @param  output 滤波结果图指针，空间大小必须至少为 width × height
 * @param  width  图像宽度（列数）
 * @param  height 图像高度（行数）
 * @retval void
 *
 * @note
 * 作用：去掉摄像头噪声，让图像更平滑。
 * 做法：每个内部像素取自己和周围 8 个邻居的平均值。
 * 图像最外圈没有完整的 8 个邻居，因此保持原始灰度值。
 */
void AverageFilter3x3(const uint8 *source, uint8 *output,
                      uint16 width, uint16 height)
{
    int16 row, col;

    if (source == 0 || output == 0 || width == 0 || height == 0) return;

    for (row = 0; row < (int16)height; row++)
    {
        for (col = 0; col < (int16)width; col++)
        {
            uint32 sum;
            uint32 pos = (uint32)row * width + (uint16)col;

            // 边缘像素（第 0 行/列或最后一行/列）没有完整邻居，直接使用原始值。
            if (row == 0 || row == (int16)height - 1
                || col == 0 || col == (int16)width - 1)
            {
                // 后面统一除以 9，因此边缘原值先乘 9，结果仍等于原始灰度。
                sum = (uint32)source[pos] * 9U;
            }
            else
            {
                // 取 3×3 共 9 个像素的和。
                sum  = source[(uint32)(row - 1) * width + (uint16)(col - 1)]; // 左上
                sum += source[(uint32)(row - 1) * width + (uint16)col];       // 正上
                sum += source[(uint32)(row - 1) * width + (uint16)(col + 1)]; // 右上
                sum += source[(uint32)row * width + (uint16)(col - 1)];       // 左
                sum += source[pos];                                           // 自己
                sum += source[(uint32)row * width + (uint16)(col + 1)];       // 右
                sum += source[(uint32)(row + 1) * width + (uint16)(col - 1)]; // 左下
                sum += source[(uint32)(row + 1) * width + (uint16)col];       // 正下
                sum += source[(uint32)(row + 1) * width + (uint16)(col + 1)]; // 右下
            }

            output[pos] = (uint8)(sum / 9U);
        }
    }
}

/**
 * @brief  大津法（Otsu Method）计算灰度分割值
 * @param  image  已滤波灰度图指针，按“行优先”连续存放
 * @param  width  图像宽度（列数）
 * @param  height 图像高度（行数）
 * @retval uint8  大津法计算结果，输入无效时返回默认值 128
 *
 * @note
 * 直方图中，位置表示灰度值 0~255，高度表示该灰度出现的像素数量。
 * 白色赛道通常形成高灰度“山”，深色背景通常形成低灰度“山”。
 * 大津法从 0~255 逐个尝试分割位置，选择类间方差最大的结果，
 * 即让背景和赛道两部分分得最彻底的位置。
 */
uint8 OtsuMethod(const uint8 *image, uint16 width, uint16 height)
{
    uint32 hist[256] = {0};
    uint32 total;
    uint32 sum_all = 0;
    uint32 w0 = 0;
    uint32 sum0 = 0;
    float best_var = 0.0f;
    uint8 threshold = 128;
    uint32 pos;
    uint16 t;

    if (image == 0 || width == 0 || height == 0) return threshold;

    total = (uint32)width * height;

    // 建立灰度直方图：hist[灰度值] = 该灰度值出现的像素数量。
    for (pos = 0; pos < total; pos++)
    {
        hist[image[pos]]++;
    }

    // 先计算全部像素的灰度总和。
    for (t = 0; t < 256; t++)
    {
        sum_all += (uint32)t * hist[t];
    }

    // 从灰度值 0 试到 255，看哪个位置作为分割值时类间方差最大。
    for (t = 0; t < 256; t++)
    {
        uint32 w1;
        float m0, m1, var;

        w0 += hist[t];                       // 灰度值 <= t 的像素归入背景
        if (w0 == 0) continue;              // 当前还没有背景像素
        sum0 += (uint32)t * hist[t];         // 累加背景灰度总和

        w1 = total - w0;                    // 剩余像素归入白色赛道
        if (w1 == 0) break;                 // 已经没有前景像素

        m0 = (float)sum0 / w0;              // 背景平均灰度
        m1 = (float)(sum_all - sum0) / w1;  // 赛道平均灰度
        var = (float)w0 * (float)w1 * (m0 - m1) * (m0 - m1);

        if (var > best_var)
        {
            best_var = var;
            threshold = (uint8)t;
        }
    }

    return threshold;
}

/**
 * @brief  最长白列边界搜索
 * @param  image           已滤波灰度图指针，按“行优先”连续存放
 * @param  width           图像宽度（列数）
 * @param  height          图像高度（行数）
 * @param  threshold       OtsuMethod() 得到的灰度分割值
 * @param  left_edge       输出：每行左边界列号
 * @param  right_edge      输出：每行右边界列号
 * @param  center_line     输出：每行中线列号
 * @param  left_found      输出：每行左侧是否找到真实白→黑跳变
 * @param  right_found     输出：每行右侧是否找到真实白→黑跳变
 * @param  left_max_count  输出：左最长白列从 row0 开始的连续白点数
 * @param  right_max_count 输出：右最长白列从 row0 开始的连续白点数
 * @retval void
 *
 * @note
 * 第一步：每列从 row0（离车最近）向下统计连续白点数量。
 * 第二步：寻找最长白列。摄像头旋转180°后数组左右与小车相反，
 *         这里直接按小车视角输出：
 *           left  = 小车左边界 = 数组大列号侧，兜底 width-1
 *           right = 小车右边界 = 数组小列号侧，兜底 0
 * 第三步：在各自最长白列的有效范围内，用白→黑跳变寻找每行边界。
 */
void LongestWhiteColumnSearch(const uint8 *image,
                              uint16 width,
                              uint16 height,
                              uint8 threshold,
                              int16 *left_edge,
                              int16 *right_edge,
                              int16 *center_line,
                              uint8 *left_found,
                              uint8 *right_found,
                              int16 *left_max_count,
                              int16 *right_max_count)
{
    int16 row, col;
    int16 mid;
    int16 left_max_col;
    int16 right_max_col;
    int16 left_valid_end;
    int16 right_valid_end;
    int16 valid_count = 0;

    if (image == 0 || left_edge == 0 || right_edge == 0 || center_line == 0
        || left_found == 0 || right_found == 0
        || left_max_count == 0 || right_max_count == 0
        || width == 0 || height == 0)
    {
        return;
    }

    // 每列从 row0 开始连续白点的数量。当前摄像头宽度为 188。
    int16 col_white_count[width];
    mid = (int16)(width / 2U);

    for (col = 0; col < (int16)width; col++)
    {
        int16 count = 0;
        for (row = 0; row < (int16)height; row++)
        {
            if (image[(uint32)row * width + (uint16)col] > threshold) count++;
            else break;
        }
        col_white_count[col] = count;
    }

    // 左最长白列（小车左=数组大列号侧）：右→左扫描，取右侧最长白列。
    left_max_col = mid;
    *left_max_count = 0;
    for (col = (int16)width - 1; col >= 0; col--)
    {
        if (col_white_count[col] > *left_max_count)
        {
            *left_max_count = col_white_count[col];
            left_max_col = col;
        }
    }

    // 右最长白列（小车右=数组小列号侧）：左→右扫描，取左侧最长白列。
    right_max_col = mid;
    *right_max_count = 0;
    for (col = 0; col < (int16)width; col++)
    {
        if (col_white_count[col] > *right_max_count)
        {
            *right_max_count = col_white_count[col];
            right_max_col = col;
        }
    }

    // 长度 L 表示从 row0 向下连续白点数，有效行范围就是 row < L。
    // 超出此范围后已遇到黑色，不再扫描更远处可能出现的孤立白块。
    left_valid_end = *left_max_count;
    right_valid_end = *right_max_count;

    for (row = 0; row < (int16)height; row++)
    {
        int16 left = (int16)width - 1;
        int16 right = 0;
        uint8 found_left = 0;
        uint8 found_right = 0;
        uint8 boundary_left = 0;
        uint8 boundary_right = 0;

        // 小车左边界：从左最长白列(数组大列号)向右搜索白→黑跳变。
        if (row < left_valid_end)
        {
            for (col = left_max_col; col < (int16)width - 1; col++)
            {
                if (image[(uint32)row * width + (uint16)col] > threshold
                    && image[(uint32)row * width + (uint16)(col + 1)] <= threshold)
                {
                    left = col;
                    found_left = 1;
                    boundary_left = 1;
                    break;
                }
            }
        }

        // 没有找到真实跳变时，左边界保持屏幕最右 width-1（数组大列号侧）。
        if (!found_left)
        {
            left = (int16)width - 1;
            found_left = 1;
        }

        // 小车右边界：从右最长白列(数组小列号)向左搜索白→黑跳变。
        if (row < right_valid_end)
        {
            for (col = right_max_col; col >= 1; col--)
            {
                if (image[(uint32)row * width + (uint16)col] > threshold
                    && image[(uint32)row * width + (uint16)(col - 1)] <= threshold)
                {
                    right = col;
                    found_right = 1;
                    boundary_right = 1;
                    break;
                }
            }
        }

        // 没有找到真实跳变时，右边界保持屏幕最左 0（数组小列号侧）。
        if (!found_right)
        {
            right = 0;
            found_right = 1;
        }

        // 小车视角下 left(数组大列号) > right(数组小列号)，检查两者相对位置。
        if (found_left && found_right && left > right)
        {
            left_edge[row] = left;
            right_edge[row] = right;
            center_line[row] = (left + right) / 2;
        }
        else if (row > 0)
        {
            // 当前行没有可靠边界时，继承上一行（更靠近车）的结果。
            left_edge[row] = left_edge[row - 1];
            right_edge[row] = right_edge[row - 1];
            center_line[row] = center_line[row - 1];
        }
        else
        {
            // row0 无数据可继承时，回到图像中心。
            left_edge[row] = mid;
            right_edge[row] = mid;
            center_line[row] = mid;
        }

        left_found[row] = boundary_left;
        right_found[row] = boundary_right;
        if (boundary_left && boundary_right) valid_count++;
    }

    // 保留与原算法一致的有效行统计过程，当前调用者暂不使用该结果。
    (void)valid_count;
}

/**
 * @brief  最小二乘法拟合中线斜率
 * @param  center_line 连续中线数组，center_line[0] 对应 row0
 * @param  point_count 从 row0 开始参与拟合的点数
 * @param  slope       输出：center = slope * row + intercept 中的 slope
 * @retval 1=拟合成功，0=输入无效或分母为0
 *
 * @note
 * row 是图像纵向坐标，center_line[row] 是中线横坐标。
 * 因此 slope 表示中线横坐标随行号变化的速度，不是实际物理角度。
 */
uint8 LeastSquaresFit(const int16 *center_line,
                      uint8 point_count,
                      float *slope)
{
    float sum_row = 0.0f;
    float sum_center = 0.0f;
    float sum_row2 = 0.0f;
    float sum_row_center = 0.0f;
    float denominator;
    uint8 row;

    if (center_line == 0 || slope == 0 || point_count < 2U) return 0;

    for (row = 0; row < point_count; row++)
    {
        float x = (float)row;
        float y = (float)center_line[row];
        sum_row += x;
        sum_center += y;
        sum_row2 += x * x;
        sum_row_center += x * y;
    }

    denominator = (float)point_count * sum_row2 - sum_row * sum_row;
    if (denominator > -0.000001f && denominator < 0.000001f) return 0;

    *slope = ((float)point_count * sum_row_center
            - sum_row * sum_center) / denominator;
    return 1;
}

static float general_limit_float(float value, float limit)
{
    if (value > limit) return limit;
    if (value < -limit) return -limit;
    return value;
}

/**
 * @brief  PD 初始化
 * @param  pd      PD 结构体指针
 * @param  kp      比例系数
 * @param  kd      微分系数
 * @param  alpha   D 项低通滤波系数
 * @param  max_out 最终输出绝对值上限
 * @retval void
 */
void General_PD_Init(tag_PD_T *pd, float kp, float kd, float alpha, float max_out)
{
    if (pd == 0) return;

    General_PD_Update(pd, kp, kd, alpha, max_out);
    General_PD_Clear(pd);
}

/**
 * @brief  更新 PD 参数，保留当前历史误差
 * @param  pd      PD 结构体指针
 * @param  kp      比例系数
 * @param  kd      微分系数
 * @param  alpha   D 项低通滤波系数
 * @param  max_out 最终输出绝对值上限
 * @retval void
 */
void General_PD_Update(tag_PD_T *pd, float kp, float kd, float alpha, float max_out)
{
    if (pd == 0) return;

    if (kp < 0.0f) kp = 0.0f;
    if (kd < 0.0f) kd = 0.0f;
    if (alpha < 0.0f) alpha = 0.0f;
    if (alpha > 1.0f) alpha = 1.0f;
    if (max_out < 0.0f) max_out = 0.0f;

    pd->fKp = kp;
    pd->fKd = kd;
    pd->alpha = alpha;
    pd->fMax_Out = max_out;
    pd->fCtrl_Out = general_limit_float(pd->fCtrl_Out, pd->fMax_Out);
}

/**
 * @brief  位置式 PD 计算
 * @param  pd    PD 结构体指针
 * @param  error 本次误差
 * @retval float 限幅后的 PD 输出
 */
float General_PD_Calculate(tag_PD_T *pd, float error)
{
    float raw_dout;

    if (pd == 0) return 0.0f;

    pd->fLast_Error = pd->fError;
    pd->fError = error;
    pd->fPout = pd->fKp * pd->fError;

    // 清空或刚进入巡线后的第一帧不计算差分，避免 D 项突然冲击电机。
    if (!pd->initialized)
    {
        raw_dout = 0.0f;
        pd->initialized = 1;
    }
    else
    {
        raw_dout = pd->fKd * (pd->fError - pd->fLast_Error);
    }

    pd->fDout = pd->alpha * raw_dout
              + (1.0f - pd->alpha) * pd->fDout;
    pd->fCtrl_Out = general_limit_float(
        pd->fPout + pd->fDout, pd->fMax_Out);

    return pd->fCtrl_Out;
}

/**
 * @brief  清空 PD 历史误差和输出
 * @param  pd PD 结构体指针
 * @retval void
 */
void General_PD_Clear(tag_PD_T *pd)
{
    if (pd == 0) return;

    pd->fError = 0.0f;
    pd->fLast_Error = 0.0f;
    pd->fPout = 0.0f;
    pd->fDout = 0.0f;
    pd->fCtrl_Out = 0.0f;
    pd->initialized = 0;
}
