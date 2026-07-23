/*
 * Motion Control.c
 * Three-wheel smart-car motion control module.
 */

#include "Motion Control.h"
#include "config.h"
#include "motor.h"

#if defined(__GNUC__)
#pragma GCC optimize ("O2")
#endif

#define MC_K_DAMP                 (0.08f)
#define MC_DEV_THRESH             (18)

#define MC_PITCH_THRESH_UP        (5.0f)
#define MC_PITCH_THRESH_DOWN      (-5.0f)
#define MC_PITCH_COMP_UP          (15)
#define MC_PITCH_COMP_DOWN        (10)

#define MC_BLIND_MAX_FRAMES       (5)
#define MC_FRAME_TIMEOUT_TICKS    (10)
#define MC_GYRO_TO_DEV_GAIN       (0.15f)

#define MC_GYRO_TURNING_THRESH    (2.0f)
#define MC_EXIT_DEV_THRESH        (8)

/* Stability layer: reject weak visual jumps before they reach the motors. */
#define MC_CONF_GOOD              (0.75f)
#define MC_CONF_USABLE            (0.35f)
#define MC_CONF_SLOW_SPEED        (0.55f)
#define MC_DEV_FILTER_FAST        (0.60f)
#define MC_DEV_FILTER_MEDIUM      (0.32f)
#define MC_DEV_FILTER_SLOW        (0.16f)
#define MC_DEV_STEP_GOOD          (7)
#define MC_DEV_STEP_MEDIUM        (4)
#define MC_DEV_STEP_LOW           (2)
#define MC_DEV_DEADBAND_IN        (2)
#define MC_DEV_DEADBAND_OUT       (4)
#define MC_STEER_STEP_GOOD        (5.0f)
#define MC_STEER_STEP_LOW         (2.5f)
#define MC_SPEED_ACCEL_STEP       (1)
#define MC_SPEED_DECEL_STEP       (3)
#define MC_UNCERTAIN_SPEED_DROP   (12)
#define MC_K_CURVE_FEEDFORWARD    (0.10f)
#define MC_CURVE_ERROR_THRESH     (10)
#define MC_CURVE_SPEED_DROP       (8)
#define MC_CROSSROAD_SPEED_DROP   (14)
#define MC_CROSSROAD_CONFIRM_FRAMES (2)
#define MC_CROSSROAD_MIN_LOCK_FRAMES (6)
#define MC_CROSSROAD_CLEAR_FRAMES (3)
#define MC_CROSSROAD_MAX_BLIND_FRAMES (24)

#define MC_IMAGE_W                (MT9V03X_W)
#define MC_IMAGE_H                (MT9V03X_H)
#define MC_OTSU_BLOCK_COUNT       (3)
#define MC_EDGE_SEARCH_WIN        (15)
#define MC_CENTER_SMOOTH_WIN      (3)
#define MC_OUTLIER_THRESH         (5)
#define MC_FORWARD_WEIGHT_NEAR    (0.6f)
#define MC_NEAR_ROWS              (40)
#define MC_LINE_VALID_MIN_WIDTH   (10)
#define MC_MAX_ROW_CANDIDATES     (4)
#define MC_SINGLE_EDGE_SLOPE_SPAN (5)
#define MC_SINGLE_EDGE_BEND_GAIN  (38)
#define MC_SINGLE_EDGE_MAX_PREVIEW (20)
#define MC_SINGLE_EDGE_MAX_PREVIEW_RATIO (10)
#define MC_SINGLE_EDGE_CURVE_RATIO (0.62f)
#define MC_SINGLE_EDGE_MID_BLEND   (0.72f)
#define MC_SINGLE_EDGE_NEAR_BLEND  (0.05f)
#define MC_SINGLE_EDGE_NORMAL_WIDTH_PERMILLE (370)
#define MC_SINGLE_EDGE_SAFE_GAP_PERCENT (30)
#define MC_SINGLE_EDGE_NORMAL_RADIUS (12)
#define MC_SINGLE_EDGE_HARD_STEP   (8)

static int16   g_left_edge[MC_IMAGE_H];
static int16   g_right_edge[MC_IMAGE_H];
static int16   g_center_line[MC_IMAGE_H];
static int16   g_raw_left[MC_IMAGE_H];
static int16   g_raw_right[MC_IMAGE_H];
static int16   g_candidate_left[MC_IMAGE_H][MC_MAX_ROW_CANDIDATES];
static int16   g_candidate_right[MC_IMAGE_H][MC_MAX_ROW_CANDIDATES];
static uint8   g_candidate_count[MC_IMAGE_H];
static int16   g_fallback_left[MC_IMAGE_H];
static int16   g_fallback_right[MC_IMAGE_H];
static uint8   g_fallback_valid[MC_IMAGE_H];
static uint8   g_whiteout_row[MC_IMAGE_H];
static int16   g_previous_center[MC_IMAGE_H];
static int16   g_whiteout_reference[MC_IMAGE_H];
static uint8   g_previous_center_valid;
static uint8   g_whiteout_active;
static uint8   g_whiteout_recovery_frames;
static uint16  g_road_count[MC_IMAGE_H];
static float   g_row_confidence[MC_IMAGE_H];
static uint8   g_raw_valid[MC_IMAGE_H];
static uint8   g_edge_valid[MC_IMAGE_H];
static int16   g_crossroad_anchor;
static int16   g_deviation;
static int16   g_visual_deviation;
static int16   g_filtered_deviation;
static uint8   g_line_valid;
static uint8   g_control_line_valid;
static uint8   g_deadband_active;
static float   g_frame_confidence;
static float   g_steer_command;
static int16   g_speed_command;
static int16   g_near_deviation;
static int16   g_far_deviation;
static int16   g_curve_error;
static uint8   g_crossroad_active;
static uint8   g_crossroad_frame_count;
static uint8   g_crossroad_lock_frames;
static uint8   g_crossroad_clear_frames;
static uint8   g_crossroad_target_valid;
static int16   g_crossroad_target;
static int16   g_crossroad_exit_row;
static int16   g_far_turn_hint;
static uint8   g_far_turn_active;
static uint8   g_parallel_single_edge_active;
static uint8   g_hard_parallel_single_edge_active;
static int16   g_parallel_single_edge_start;
static int16   g_last_valid_deviation;
static float   g_last_valid_gyro_z;
static uint8   g_blind_frame_count;
static uint8   g_no_frame_ticks;
static uint8   g_ever_had_valid_line;

static float   g_roll, g_pitch, g_yaw;
static float   g_gyro_z;

static int16   g_motor_left;
static int16   g_motor_right;

static int16   g_cruise_speed = 40;
static float   g_k_steer      = 0.25f;
static int16   g_curve_slow   = 8;

static void  mc_image_process(void);
static void  mc_image_center_smooth(void);
static void  mc_smooth_series(int16 *values, int16 win, int16 outlier_thresh);
static void  mc_image_forward_weight(void);
static void  mc_update_visual_stability(void);
static void  mc_update_crossroad_state(uint8 target_detected, uint8 branch_detected);
static void  mc_update_row_confidence(void);
static void  mc_regularize_center_path(void);
static uint8 mc_mark_near_whiteout(void);
static void  mc_apply_whiteout_history(uint8 detected);
static void  mc_reconstruct_single_edge_center(void);
static uint8 mc_enforce_single_edge_center(void);
static void  mc_enforce_parallel_single_edge(void);
static void  mc_enforce_single_edge_safety(void);
static int16 mc_local_edge_normal_scale(int16 row, uint8 right_edge_visible);
static void  mc_enforce_far_turn_entry(void);
static void  mc_regularize_single_edge_control_path(void);
static int16 mc_center_road_visible_start(void);
static void  mc_limit_center_shape(void);
static void  mc_limit_center_temporal(void);
static uint8 mc_solve_3x3(float matrix[3][3], float vector[3], float result[3]);
static void  mc_imu_read_and_fuse(void);
static void  mc_steering_control(void);
static void  mc_motor_execute(int16 left, int16 right);

static int16 clamp_i16(int16 val, int16 min, int16 max);
static uint8 mc_detect_crossroad(void);
static void  mc_straighten_crossroad_center(void);
static void  mc_enforce_locked_crossroad_straight(void);

void MotionControl_Init(void)
{
    motor_init();
    mt9v03x_init();

    imu_init_ok = (imu660ra_init() == 0);

    g_deviation = 0;
    g_visual_deviation = 0;
    g_filtered_deviation = 0;
    g_line_valid = 0;
    g_control_line_valid = 0;
    g_deadband_active = 1;
    g_frame_confidence = 0.0f;
    g_steer_command = 0.0f;
    g_speed_command = 0;
    g_near_deviation = 0;
    g_far_deviation = 0;
    g_curve_error = 0;
    g_crossroad_active = 0;
    g_crossroad_frame_count = 0;
    g_crossroad_lock_frames = 0;
    g_crossroad_clear_frames = 0;
    g_crossroad_target_valid = 0;
    g_crossroad_target = MC_IMAGE_W / 2;
    g_crossroad_exit_row = 0;
    g_far_turn_hint = 0;
    g_far_turn_active = 0;
    g_previous_center_valid = 0;
    g_whiteout_active = 0;
    g_whiteout_recovery_frames = 0;
    g_crossroad_anchor = MC_IMAGE_W / 2;
    g_last_valid_deviation = 0;
    g_last_valid_gyro_z = 0.0f;
    g_blind_frame_count = 0;
    g_no_frame_ticks = 0;
    g_ever_had_valid_line = 0;
    g_roll = g_pitch = g_yaw = 0.0f;
    g_gyro_z = 0.0f;
    g_motor_left = 0;
    g_motor_right = 0;

    for(uint16 i = 0; i < MC_IMAGE_H; i++)
    {
        g_left_edge[i] = MC_IMAGE_W / 2;
        g_right_edge[i] = MC_IMAGE_W / 2;
        g_center_line[i] = MC_IMAGE_W / 2;
        g_previous_center[i] = MC_IMAGE_W / 2;
        g_whiteout_reference[i] = MC_IMAGE_W / 2;
        g_whiteout_row[i] = 0;
    }
}

void MotionControl_Update(void)
{
    mc_imu_read_and_fuse();

    if(mt9v03x_finish_flag)
    {
        mt9v03x_finish_flag = 0;
        g_no_frame_ticks = 0;
        DVP->CR0 &= ~0x01;
        mc_image_process();
        mc_image_center_smooth();
        mc_image_forward_weight();
        mc_update_visual_stability();
        DVP->CR0 |= 0x01;
    }
    else
    {
        if(g_no_frame_ticks < 255) g_no_frame_ticks++;
        if(g_no_frame_ticks >= MC_FRAME_TIMEOUT_TICKS) g_control_line_valid = 0;
    }

    if(g_control_line_valid)
    {
        g_ever_had_valid_line = 1;
        g_last_valid_deviation = g_deviation;
        g_last_valid_gyro_z = g_gyro_z;
        g_blind_frame_count = 0;
    }
    else if(g_blind_frame_count < MC_BLIND_MAX_FRAMES)
    {
        g_deviation = g_last_valid_deviation + (int16)(g_gyro_z * MC_GYRO_TO_DEV_GAIN);
        g_blind_frame_count++;
    }

    mc_steering_control();
}

void MotionControl_Stop(void)
{
    g_speed_command = 0;
    g_steer_command = 0.0f;
    g_motor_left = 0;
    g_motor_right = 0;
    motor_stop_all();
}

int16 MotionControl_GetDeviation(void)
{
    return g_deviation;
}

void MotionControl_GetIMUAngles(float *roll, float *pitch, float *yaw)
{
    if(roll)  *roll = g_roll;
    if(pitch) *pitch = g_pitch;
    if(yaw)   *yaw = g_yaw;
}

void MotionControl_GetMotorOutput(int16 *left, int16 *right)
{
    if(left)  *left = g_motor_left;
    if(right) *right = g_motor_right;
}

static void mc_image_process(void)
{
    int16 row, col, t;
    int16 block_rows = MC_IMAGE_H / MC_OTSU_BLOCK_COUNT;
    int16 best_threshold;
    float best_variance;
    uint8 filtered;
    uint32 sum;

    uint32 hist[MC_OTSU_BLOCK_COUNT][256];
    uint32 total_pixels[MC_OTSU_BLOCK_COUNT];
    uint8 otsu_thresholds[MC_OTSU_BLOCK_COUNT];

    static int16 component_left[MC_IMAGE_W / 2 + 1];
    static int16 component_right[MC_IMAGE_W / 2 + 1];

    for(t = 0; t < MC_OTSU_BLOCK_COUNT; t++)
    {
        total_pixels[t] = 0;
        for(int16 h = 0; h < 256; h++) hist[t][h] = 0;
    }

    for(row = 0; row < MC_IMAGE_H; row++)
    {
        uint8 b = (uint8)(row / block_rows);
        if(b >= MC_OTSU_BLOCK_COUNT) b = MC_OTSU_BLOCK_COUNT - 1;

        for(col = 0; col < MC_IMAGE_W; col++)
        {
            if(row == 0 || row == MC_IMAGE_H - 1 || col == 0 || col == MC_IMAGE_W - 1)
            {
                filtered = mt9v03x_image[row][col];
            }
            else
            {
                sum  = mt9v03x_image[row - 1][col - 1];
                sum += mt9v03x_image[row - 1][col];
                sum += mt9v03x_image[row - 1][col + 1];
                sum += mt9v03x_image[row][col - 1];
                sum += mt9v03x_image[row][col];
                sum += mt9v03x_image[row][col + 1];
                sum += mt9v03x_image[row + 1][col - 1];
                sum += mt9v03x_image[row + 1][col];
                sum += mt9v03x_image[row + 1][col + 1];
                filtered = (uint8)(sum / 9);
            }
            hist[b][filtered]++;
            total_pixels[b]++;
        }
    }

    for(uint8 b = 0; b < MC_OTSU_BLOCK_COUNT; b++)
    {
        if(total_pixels[b] == 0)
        {
            otsu_thresholds[b] = 128;
            continue;
        }

        uint32 sum_all = 0;
        for(t = 0; t < 256; t++) sum_all += t * hist[b][t];

        uint32 w0 = 0, sum0 = 0;
        best_threshold = 128;
        best_variance = 0.0f;

        for(t = 0; t < 256; t++)
        {
            w0 += hist[b][t];
            if(w0 == 0) continue;
            sum0 += t * hist[b][t];

            uint32 w1 = total_pixels[b] - w0;
            if(w1 == 0) break;

            float mean0 = (float)sum0 / (float)w0;
            float mean1 = (float)(sum_all - sum0) / (float)w1;
            float var = (float)w0 * (float)w1 * (mean0 - mean1) * (mean0 - mean1);
            if(var > best_variance)
            {
                best_variance = var;
                best_threshold = t;
            }
        }
        otsu_thresholds[b] = (uint8)best_threshold;
    }

    for(row = 0; row < MC_IMAGE_H; row++)
    {
        uint8 b = (uint8)(row / block_rows);
        uint8 thresh;
        int16 min_run = MC_LINE_VALID_MIN_WIDTH / 2;
        int16 max_gap = MC_EDGE_SEARCH_WIN / 3;
        int16 run_start = -1;
        int16 cur_left = 0, cur_right = 0;
        int16 best_width = -1;
        int16 row_left = MC_IMAGE_W - 1, row_right = 0;
        int16 component_count = 0;
        int16 related_min_width;
        uint8 have_current = 0;
        uint16 road_count = 0;

        if(b >= MC_OTSU_BLOCK_COUNT) b = MC_OTSU_BLOCK_COUNT - 1;
        thresh = otsu_thresholds[b];
        if(min_run < 2) min_run = 2;
        if(max_gap < 1) max_gap = 1;

        g_raw_valid[row] = 0;
        g_edge_valid[row] = 0;
        g_raw_left[row] = MC_IMAGE_W / 2;
        g_raw_right[row] = MC_IMAGE_W / 2;
        g_candidate_count[row] = 0;

        for(col = 0; col <= MC_IMAGE_W; col++)
        {
            uint8 road = 0;
            if(col < MC_IMAGE_W && mt9v03x_image[row][col] > thresh) road = 1;
            if(road) road_count++;

            if(road)
            {
                if(run_start < 0) run_start = col;
            }
            else if(run_start >= 0)
            {
                int16 span_left = run_start;
                int16 span_right = col - 1;
                int16 span_width = span_right - span_left + 1;

                if(span_width >= min_run)
                {
                    if(!have_current)
                    {
                        cur_left = span_left;
                        cur_right = span_right;
                        have_current = 1;
                    }
                    else if(span_left - cur_right - 1 <= max_gap)
                    {
                        cur_right = span_right;
                    }
                    else
                    {
                        int16 cur_width = cur_right - cur_left + 1;
                        if(cur_width > best_width)
                        {
                            best_width = cur_width;
                        }
                        if(cur_width >= MC_LINE_VALID_MIN_WIDTH
                           && component_count < (MC_IMAGE_W / 2 + 1))
                        {
                            component_left[component_count] = cur_left;
                            component_right[component_count] = cur_right;
                            component_count++;
                        }
                        cur_left = span_left;
                        cur_right = span_right;
                    }
                }
                run_start = -1;
            }
        }

        g_road_count[row] = road_count;

        if(have_current)
        {
            int16 cur_width = cur_right - cur_left + 1;
            if(cur_width > best_width)
            {
                best_width = cur_width;
            }
            if(cur_width >= MC_LINE_VALID_MIN_WIDTH
               && component_count < (MC_IMAGE_W / 2 + 1))
            {
                component_left[component_count] = cur_left;
                component_right[component_count] = cur_right;
                component_count++;
            }
        }

        if(best_width >= MC_LINE_VALID_MIN_WIDTH)
        {
            related_min_width = (best_width * 2 + 4) / 5;
            if(related_min_width < MC_LINE_VALID_MIN_WIDTH)
            {
                related_min_width = MC_LINE_VALID_MIN_WIDTH;
            }

            for(int16 i = 0; i < component_count; i++)
            {
                int16 component_width = component_right[i] - component_left[i] + 1;
                if(component_width >= related_min_width)
                {
                    if(component_left[i] < row_left) row_left = component_left[i];
                    if(component_right[i] > row_right) row_right = component_right[i];
                    g_raw_valid[row] = 1;

                    /* Keep plausible road segments separately. Their identity is
                       resolved by cross-row continuity below, not by x-order. */
                    if(g_candidate_count[row] < MC_MAX_ROW_CANDIDATES)
                    {
                        uint8 slot = g_candidate_count[row]++;
                        g_candidate_left[row][slot] = component_left[i];
                        g_candidate_right[row][slot] = component_right[i];
                    }
                }
            }
            if(g_raw_valid[row])
            {
                g_raw_left[row] = row_left;
                g_raw_right[row] = row_right;
            }
        }
    }

    int16 seed = -1;
    int16 best_score = -32768;
    for(row = MC_IMAGE_H / 3; row < MC_IMAGE_H; row++)
    {
        for(uint8 candidate = 0; candidate < g_candidate_count[row]; candidate++)
        {
            int16 left = g_candidate_left[row][candidate];
            int16 right = g_candidate_right[row][candidate];
            int16 width = right - left;
            int16 center = (left + right) / 2;
            int16 delta = center - (MC_IMAGE_W / 2);
            int16 score;
            if(delta < 0) delta = -delta;
            score = width * 4 - delta;

            if(width >= MC_LINE_VALID_MIN_WIDTH && score > best_score)
            {
                best_score = score;
                seed = row;
                g_left_edge[seed] = left;
                g_right_edge[seed] = right;
            }
        }
    }

    if(seed < 0)
    {
        for(row = 0; row < MC_IMAGE_H; row++)
        {
            g_left_edge[row] = 0;
            g_right_edge[row] = MC_IMAGE_W - 1;
        }
        return;
    }

    g_edge_valid[seed] = 1;

    for(int8 dir = -1; dir <= 1; dir += 2)
    {
        int16 start_row = seed + dir;
        int16 stop_row = (dir < 0) ? -1 : MC_IMAGE_H;
        int16 last_left = g_left_edge[seed];
        int16 last_right = g_right_edge[seed];
        int16 slope_left = 0;
        int16 slope_right = 0;
        int16 max_jump = MC_EDGE_SEARCH_WIN * 2;
        if(max_jump < MC_IMAGE_W / 5) max_jump = MC_IMAGE_W / 5;

        for(row = start_row; row != stop_row; row += dir)
        {
            int16 predicted_left = clamp_i16(last_left + slope_left, 0, MC_IMAGE_W - 1);
            int16 predicted_right = clamp_i16(last_right + slope_right, 0, MC_IMAGE_W - 1);
            uint8 accepted = 0;

            int16 selected = -1;
            int16 selected_score = 32767;

            for(uint8 candidate = 0; candidate < g_candidate_count[row]; candidate++)
            {
                int16 left = g_candidate_left[row][candidate];
                int16 right = g_candidate_right[row][candidate];
                int16 center_raw = (left + right) / 2;
                int16 center_pred = (predicted_left + predicted_right) / 2;
                int16 center_delta = center_raw - center_pred;
                int16 width_delta = (right - left) - (predicted_right - predicted_left);
                int16 edge_delta = (left - predicted_left);
                int16 right_delta = (right - predicted_right);
                int16 border_penalty = 0;
                int16 score;

                if(center_delta < 0) center_delta = -center_delta;
                if(width_delta < 0) width_delta = -width_delta;
                if(edge_delta < 0) edge_delta = -edge_delta;
                if(right_delta < 0) right_delta = -right_delta;
                if(left <= 1 && predicted_left > MC_EDGE_SEARCH_WIN)
                {
                    border_penalty += MC_EDGE_SEARCH_WIN;
                }
                if(right >= MC_IMAGE_W - 2 && predicted_right < MC_IMAGE_W - 1 - MC_EDGE_SEARCH_WIN)
                {
                    border_penalty += MC_EDGE_SEARCH_WIN;
                }
                score = center_delta * 4 + width_delta * 2
                    + (edge_delta + right_delta) / 2 + border_penalty;
                if(score < selected_score)
                {
                    selected_score = score;
                    selected = candidate;
                }
            }

            if(selected >= 0)
            {
                int16 left = g_candidate_left[row][selected];
                int16 right = g_candidate_right[row][selected];
                int16 center_raw = (left + right) / 2;
                int16 center_pred = (predicted_left + predicted_right) / 2;
                int16 center_delta = center_raw - center_pred;
                int16 width_delta = (right - left) - (predicted_right - predicted_left);
                int16 max_width_delta = MC_EDGE_SEARCH_WIN * 3;

                if(center_delta < 0) center_delta = -center_delta;
                if(width_delta < 0) width_delta = -width_delta;
                if(max_width_delta < MC_IMAGE_W / 2) max_width_delta = MC_IMAGE_W / 2;
                if(center_delta <= max_jump && width_delta <= max_width_delta)
                {
                    g_left_edge[row] = left;
                    g_right_edge[row] = right;
                    g_edge_valid[row] = 1;
                    accepted = 1;
                }
            }

            if(!accepted)
            {
                g_left_edge[row] = predicted_left;
                g_right_edge[row] = predicted_right;
                if(g_right_edge[row] - g_left_edge[row] < MC_LINE_VALID_MIN_WIDTH)
                {
                    g_right_edge[row] = g_left_edge[row] + MC_LINE_VALID_MIN_WIDTH;
                    if(g_right_edge[row] >= MC_IMAGE_W)
                    {
                        g_right_edge[row] = MC_IMAGE_W - 1;
                        g_left_edge[row] = g_right_edge[row] - MC_LINE_VALID_MIN_WIDTH;
                    }
                }
            }

            slope_left = g_left_edge[row] - last_left;
            slope_right = g_right_edge[row] - last_right;
            slope_left = clamp_i16(slope_left, -MC_EDGE_SEARCH_WIN, MC_EDGE_SEARCH_WIN);
            slope_right = clamp_i16(slope_right, -MC_EDGE_SEARCH_WIN, MC_EDGE_SEARCH_WIN);
            last_left = g_left_edge[row];
            last_right = g_right_edge[row];
        }
    }

    /* The older broad envelope is retained as a safety path. A single selected
       component takes over only when its row-to-row motion is clearly smoother. */
    {
        int16 fallback_seed = -1;
        int16 fallback_score = -32768;
        int16 candidate_valid_count = 0;
        int16 fallback_valid_count = 0;
        int32 candidate_motion = 0;
        int32 fallback_motion = 0;

        for(row = 0; row < MC_IMAGE_H; row++)
        {
            g_fallback_left[row] = MC_IMAGE_W / 2;
            g_fallback_right[row] = MC_IMAGE_W / 2;
            g_fallback_valid[row] = 0;
        }
        for(row = MC_IMAGE_H / 3; row < MC_IMAGE_H; row++)
        {
            if(g_raw_valid[row])
            {
                int16 width = g_raw_right[row] - g_raw_left[row];
                int16 center = (g_raw_left[row] + g_raw_right[row]) / 2;
                int16 delta = center - (MC_IMAGE_W / 2);
                int16 score;
                if(delta < 0) delta = -delta;
                score = width * 4 - delta;
                if(width >= MC_LINE_VALID_MIN_WIDTH && score > fallback_score)
                {
                    fallback_score = score;
                    fallback_seed = row;
                    g_fallback_left[row] = g_raw_left[row];
                    g_fallback_right[row] = g_raw_right[row];
                }
            }
        }

        if(fallback_seed >= 0)
        {
            g_fallback_valid[fallback_seed] = 1;
            for(int8 dir = -1; dir <= 1; dir += 2)
            {
                int16 start_row = fallback_seed + dir;
                int16 stop_row = (dir < 0) ? -1 : MC_IMAGE_H;
                int16 last_left = g_fallback_left[fallback_seed];
                int16 last_right = g_fallback_right[fallback_seed];
                int16 slope_left = 0;
                int16 slope_right = 0;
                int16 max_jump = MC_EDGE_SEARCH_WIN * 2;
                if(max_jump < MC_IMAGE_W / 5) max_jump = MC_IMAGE_W / 5;

                for(row = start_row; row != stop_row; row += dir)
                {
                    int16 predicted_left = clamp_i16(last_left + slope_left, 0, MC_IMAGE_W - 1);
                    int16 predicted_right = clamp_i16(last_right + slope_right, 0, MC_IMAGE_W - 1);
                    uint8 accepted = 0;
                    if(g_raw_valid[row])
                    {
                        int16 center_raw = (g_raw_left[row] + g_raw_right[row]) / 2;
                        int16 center_pred = (predicted_left + predicted_right) / 2;
                        int16 center_delta = center_raw - center_pred;
                        int16 width_delta = (g_raw_right[row] - g_raw_left[row])
                            - (predicted_right - predicted_left);
                        int16 max_width_delta = MC_EDGE_SEARCH_WIN * 3;
                        if(center_delta < 0) center_delta = -center_delta;
                        if(width_delta < 0) width_delta = -width_delta;
                        if(max_width_delta < MC_IMAGE_W / 2) max_width_delta = MC_IMAGE_W / 2;
                        if(center_delta <= max_jump && width_delta <= max_width_delta)
                        {
                            g_fallback_left[row] = g_raw_left[row];
                            g_fallback_right[row] = g_raw_right[row];
                            g_fallback_valid[row] = 1;
                            accepted = 1;
                        }
                    }
                    if(!accepted)
                    {
                        g_fallback_left[row] = predicted_left;
                        g_fallback_right[row] = predicted_right;
                        if(g_fallback_right[row] - g_fallback_left[row] < MC_LINE_VALID_MIN_WIDTH)
                        {
                            g_fallback_right[row] = g_fallback_left[row] + MC_LINE_VALID_MIN_WIDTH;
                            if(g_fallback_right[row] >= MC_IMAGE_W)
                            {
                                g_fallback_right[row] = MC_IMAGE_W - 1;
                                g_fallback_left[row] = g_fallback_right[row] - MC_LINE_VALID_MIN_WIDTH;
                            }
                        }
                    }
                    slope_left = clamp_i16(g_fallback_left[row] - last_left,
                                           -MC_EDGE_SEARCH_WIN, MC_EDGE_SEARCH_WIN);
                    slope_right = clamp_i16(g_fallback_right[row] - last_right,
                                            -MC_EDGE_SEARCH_WIN, MC_EDGE_SEARCH_WIN);
                    last_left = g_fallback_left[row];
                    last_right = g_fallback_right[row];
                }
            }
        }

        for(row = 0; row < MC_IMAGE_H; row++)
        {
            if(g_edge_valid[row]) candidate_valid_count++;
            if(g_fallback_valid[row]) fallback_valid_count++;
            if(row > 0 && g_edge_valid[row] && g_edge_valid[row - 1])
            {
                int16 width_delta = (g_right_edge[row] - g_left_edge[row])
                    - (g_right_edge[row - 1] - g_left_edge[row - 1]);
                candidate_motion += (g_left_edge[row] > g_left_edge[row - 1])
                    ? g_left_edge[row] - g_left_edge[row - 1]
                    : g_left_edge[row - 1] - g_left_edge[row];
                candidate_motion += (g_right_edge[row] > g_right_edge[row - 1])
                    ? g_right_edge[row] - g_right_edge[row - 1]
                    : g_right_edge[row - 1] - g_right_edge[row];
                candidate_motion += (width_delta < 0) ? -width_delta : width_delta;
            }
            if(row > 0 && g_fallback_valid[row] && g_fallback_valid[row - 1])
            {
                int16 width_delta = (g_fallback_right[row] - g_fallback_left[row])
                    - (g_fallback_right[row - 1] - g_fallback_left[row - 1]);
                fallback_motion += (g_fallback_left[row] > g_fallback_left[row - 1])
                    ? g_fallback_left[row] - g_fallback_left[row - 1]
                    : g_fallback_left[row - 1] - g_fallback_left[row];
                fallback_motion += (g_fallback_right[row] > g_fallback_right[row - 1])
                    ? g_fallback_right[row] - g_fallback_right[row - 1]
                    : g_fallback_right[row - 1] - g_fallback_right[row];
                fallback_motion += (width_delta < 0) ? -width_delta : width_delta;
            }
        }

        if(candidate_valid_count + ((MC_IMAGE_H / 12) > 4 ? (MC_IMAGE_H / 12) : 4)
           < fallback_valid_count || candidate_motion * 100 > fallback_motion * 82)
        {
            for(row = 0; row < MC_IMAGE_H; row++)
            {
                g_left_edge[row] = g_fallback_left[row];
                g_right_edge[row] = g_fallback_right[row];
                g_edge_valid[row] = g_fallback_valid[row];
            }
        }
    }

    mc_update_row_confidence();
    mc_smooth_series(g_left_edge, MC_CENTER_SMOOTH_WIN, MC_OUTLIER_THRESH * 2);
    mc_smooth_series(g_right_edge, MC_CENTER_SMOOTH_WIN, MC_OUTLIER_THRESH * 2);
}

static void mc_smooth_series(int16 *values, int16 win, int16 outlier_thresh)
{
    static int16 original[MC_IMAGE_H];
    int16 radius;

    if(MC_IMAGE_H < 3 || win <= 1) return;
    radius = win / 2;
    if(radius < 1) radius = 1;

    for(int16 row = 0; row < MC_IMAGE_H; row++) original[row] = values[row];

    for(int16 row = 1; row < MC_IMAGE_H - 1; row++)
    {
        int16 start = row - radius;
        int16 end = row + radius + 1;
        int32 sum = 0;
        int16 count = 0;
        int16 smoothed;

        if(start < 0) start = 0;
        if(end > MC_IMAGE_H) end = MC_IMAGE_H;
        for(int16 i = start; i < end; i++)
        {
            sum += original[i];
            count++;
        }
        smoothed = (int16)(sum / count);
        if(values[row] > smoothed + outlier_thresh
           || values[row] < smoothed - outlier_thresh)
        {
            values[row] = smoothed;
        }
    }
}

static void mc_image_center_smooth(void)
{
    static int16 original[MC_IMAGE_H];
    int16 row;
    int16 center_visible_start;
    int16 valid_count = 0;
    int16 radius = (MC_CENTER_SMOOTH_WIN + 4) / 2;
    uint8 whiteout_detected;

    for(row = 0; row < MC_IMAGE_H; row++)
    {
        g_center_line[row] = (g_left_edge[row] + g_right_edge[row]) / 2;
    }
    mc_reconstruct_single_edge_center();

    for(row = 1; row < MC_IMAGE_H - 1; row++)
    {
        int16 smoothed = (g_center_line[row - 1] + g_center_line[row] + g_center_line[row + 1]) / 3;
        if(g_center_line[row] > smoothed + MC_OUTLIER_THRESH
           || g_center_line[row] < smoothed - MC_OUTLIER_THRESH)
        {
            g_center_line[row] = smoothed;
        }
    }

    for(row = 0; row < MC_IMAGE_H; row++) original[row] = g_center_line[row];
    if(radius < 1) radius = 1;

    for(row = 0; row < MC_IMAGE_H; row++)
    {
        int16 start = row - radius;
        int16 end = row + radius + 1;
        int32 sum = 0;
        int16 count = 0;
        int16 avg;
        int16 blended;

        if(start < 0) start = 0;
        if(end > MC_IMAGE_H) end = MC_IMAGE_H;
        for(int16 i = start; i < end; i++)
        {
            sum += original[i];
            count++;
        }
        avg = (int16)(sum / count);
        blended = (int16)((original[row] * 2 + avg) / 3);
        g_center_line[row] = clamp_i16(blended, g_left_edge[row], g_right_edge[row]);
    }

    {
        uint8 branch_detected = mc_detect_crossroad();
        mc_update_crossroad_state(g_crossroad_target_valid, branch_detected);
        if(g_crossroad_active
           || (branch_detected && (g_crossroad_target_valid || !g_far_turn_active)))
        {
            mc_straighten_crossroad_center();
        }
    }

    center_visible_start = mc_center_road_visible_start();
    for(row = 0; row < center_visible_start; row++) g_row_confidence[row] = 0.0f;

    whiteout_detected = mc_mark_near_whiteout();
    mc_regularize_center_path();
    mc_apply_whiteout_history(whiteout_detected);
    if(mc_enforce_single_edge_center())
    {
        mc_regularize_single_edge_control_path();
        mc_limit_center_shape();
    }
    if(g_far_turn_active && !g_crossroad_target_valid) mc_enforce_far_turn_entry();
    mc_limit_center_temporal();
    if(g_hard_parallel_single_edge_active) mc_enforce_parallel_single_edge();
    mc_enforce_single_edge_safety();
    if(g_crossroad_active)
    {
        mc_enforce_locked_crossroad_straight();
        mc_limit_center_temporal();
    }
    for(row = 0; row < center_visible_start; row++) g_row_confidence[row] = 0.0f;

    for(row = 0; row < MC_IMAGE_H; row++)
    {
        if(!g_whiteout_row[row] && g_raw_valid[row] && g_edge_valid[row]
           && g_right_edge[row] - g_left_edge[row] >= MC_LINE_VALID_MIN_WIDTH)
        {
            valid_count++;
        }
    }

    g_line_valid = (valid_count >= MC_IMAGE_H / 4
        || (g_whiteout_active && g_previous_center_valid)) ? 1 : 0;
    for(row = 0; row < MC_IMAGE_H; row++) g_previous_center[row] = g_center_line[row];
    if(g_line_valid) g_previous_center_valid = 1;
}

static void mc_reconstruct_single_edge_center(void)
{
    int16 start = MC_IMAGE_H / 3;
    int16 near_start = (MC_IMAGE_H * 2) / 5;
    int16 min_rows = MC_IMAGE_H / 15;
    int16 full_white_rows = 0;
    int16 left_missing_rows = 0;
    int16 right_missing_rows = 0;
    int32 scale_sum = 0;
    int16 scale_count = 0;
    int16 width_scale = 100;
    uint8 left_slope_hist[9] = {0};
    uint8 right_slope_hist[9] = {0};
    int16 left_slope_samples = 0;
    int16 right_slope_samples = 0;
    int16 left_slope_q10 = 0;
    int16 right_slope_q10 = 0;
    int16 bend_knee = (MC_IMAGE_H * 5) / 8;
    int16 paired_run = 0;
    int16 max_paired_run = 0;
    int16 parallel_start = (MC_IMAGE_H * 48) / 100;
    int16 parallel_span = MC_IMAGE_H / 10;
    int16 parallel_half_width;
    uint8 parallel_mode = 0;
    uint8 normal_offset_mode = 0;
    uint8 fixed_offset_mode = 0;
    int16 geometric_left_missing = 0;
    int16 geometric_right_missing = 0;

    g_far_turn_hint = 0;
    g_far_turn_active = 0;
    g_parallel_single_edge_active = 0;
    g_hard_parallel_single_edge_active = 0;
    g_parallel_single_edge_start = 0;
    if(min_rows < 8) min_rows = 8;
    for(int16 row = 0; row < MC_IMAGE_H; row++)
    {
        g_fallback_valid[row] = 0;
        if(row >= near_start && g_road_count[row] >= (MC_IMAGE_W * 90) / 100
           && g_left_edge[row] <= 2 && g_right_edge[row] >= MC_IMAGE_W - 3)
        {
            full_white_rows++;
        }
    }
    if(full_white_rows >= ((MC_IMAGE_H / 16) > 7 ? MC_IMAGE_H / 16 : 7)) return;

    for(int16 row = 0; row < MC_IMAGE_H; row++)
    {
        if(g_left_edge[row] <= 2 && g_right_edge[row] < MC_IMAGE_W - 3)
        {
            geometric_left_missing++;
        }
        if(g_right_edge[row] >= MC_IMAGE_W - 3 && g_left_edge[row] > 2)
        {
            geometric_right_missing++;
        }
        if(g_edge_valid[row] && g_left_edge[row] > 2
           && g_right_edge[row] < MC_IMAGE_W - 3)
        {
            int16 observed = (g_right_edge[row] - g_left_edge[row]) / 2;
            int16 calibrated = (int16)(((int32)MC_IMAGE_W * 65) / 1000
                + ((int32)MC_IMAGE_W * 370 * row) / (1000 * (MC_IMAGE_H - 1)));
            int16 scale = (calibrated > 0) ? (observed * 100) / calibrated : 100;
            if(scale >= 60 && scale <= 140)
            {
                scale_sum += scale;
                scale_count++;
            }
            if(row >= start)
            {
                paired_run++;
                if(paired_run > max_paired_run) max_paired_run = paired_run;
            }
        }
        else if(row >= start)
        {
            paired_run = 0;
        }
        if(row < start || !g_raw_valid[row] || !g_edge_valid[row]
           || g_road_count[row] < MC_LINE_VALID_MIN_WIDTH)
        {
            continue;
        }
        if(g_left_edge[row] <= 2 && g_right_edge[row] < MC_IMAGE_W - 3)
        {
            left_missing_rows++;
        }
        if(g_right_edge[row] >= MC_IMAGE_W - 3 && g_left_edge[row] > 2)
        {
            right_missing_rows++;
        }
    }
    if(scale_count >= 4) width_scale = (int16)(scale_sum / scale_count);

    for(int16 row = start + MC_SINGLE_EDGE_SLOPE_SPAN; row < MC_IMAGE_H; row++)
    {
        uint8 left_span_valid = 1;
        uint8 right_span_valid = 1;
        for(int16 index = row - MC_SINGLE_EDGE_SLOPE_SPAN; index <= row; index++)
        {
            if(!g_raw_valid[index] || !g_edge_valid[index]
               || g_left_edge[index] > 2 || g_right_edge[index] >= MC_IMAGE_W - 3)
            {
                left_span_valid = 0;
            }
            if(!g_raw_valid[index] || !g_edge_valid[index]
               || g_right_edge[index] < MC_IMAGE_W - 3 || g_left_edge[index] <= 2)
            {
                right_span_valid = 0;
            }
        }
        if(left_span_valid)
        {
            int16 delta = g_right_edge[row] - g_right_edge[row - MC_SINGLE_EDGE_SLOPE_SPAN];
            if(delta > 0)
            {
                if(delta > 8) delta = 8;
                left_slope_hist[delta]++;
                left_slope_samples++;
            }
        }
        if(right_span_valid)
        {
            int16 delta = g_left_edge[row - MC_SINGLE_EDGE_SLOPE_SPAN] - g_left_edge[row];
            if(delta > 0)
            {
                if(delta > 8) delta = 8;
                right_slope_hist[delta]++;
                right_slope_samples++;
            }
        }
    }
    if(left_slope_samples >= 5)
    {
        int16 accumulated = 0;
        for(int16 delta = 1; delta <= 8; delta++)
        {
            accumulated += left_slope_hist[delta];
            if(accumulated * 2 >= left_slope_samples)
            {
                left_slope_q10 = delta * 2;
                break;
            }
        }
    }
    if(right_slope_samples >= 5)
    {
        int16 accumulated = 0;
        for(int16 delta = 1; delta <= 8; delta++)
        {
            accumulated += right_slope_hist[delta];
            if(accumulated * 2 >= right_slope_samples)
            {
                right_slope_q10 = delta * 2;
                break;
            }
        }
    }
    if(max_paired_run >= 16)
    {
        left_slope_q10 = 0;
        right_slope_q10 = 0;
    }
    if(parallel_span < 8) parallel_span = 8;
    parallel_half_width = (int16)(((int32)MC_IMAGE_W * 410 + 500) / 1000);
    {
        int16 dominant_rows = (left_missing_rows > right_missing_rows)
            ? left_missing_rows : right_missing_rows;
        int16 dominant_slope = (left_missing_rows >= right_missing_rows)
            ? left_slope_q10 : right_slope_q10;
        parallel_mode = (dominant_rows >= MC_IMAGE_H / 2
            && dominant_slope >= 3) ? 1 : 0;
        {
            int16 geometric_dominant = (geometric_left_missing > geometric_right_missing)
                ? geometric_left_missing : geometric_right_missing;
            int16 geometric_opposite = (geometric_left_missing < geometric_right_missing)
                ? geometric_left_missing : geometric_right_missing;
            normal_offset_mode = (parallel_mode
                && geometric_dominant < (MC_IMAGE_H * 85) / 100
                && geometric_opposite < MC_IMAGE_H / 10) ? 1 : 0;
            fixed_offset_mode = (parallel_mode
                && geometric_opposite >= MC_IMAGE_H / 10) ? 1 : 0;
        }
        g_parallel_single_edge_active = parallel_mode;
        g_hard_parallel_single_edge_active = fixed_offset_mode;
        g_parallel_single_edge_start = parallel_start;
    }

    for(int16 row = start; row < MC_IMAGE_H; row++)
    {
        int16 calibrated;
        int16 half_width;
        int16 anticipation = 0;
        int16 parallel_blend_q10 = 0;
        if(!g_raw_valid[row] || !g_edge_valid[row]
           || g_road_count[row] < MC_LINE_VALID_MIN_WIDTH)
        {
            continue;
        }
        calibrated = (int16)(((int32)MC_IMAGE_W * 65) / 1000
            + ((int32)MC_IMAGE_W * 370 * row) / (1000 * (MC_IMAGE_H - 1)));
        half_width = (calibrated * width_scale) / 100;
        if(parallel_mode && row > parallel_start)
        {
            parallel_blend_q10 = ((row - parallel_start) * 1000) / parallel_span;
            if(parallel_blend_q10 > 1000) parallel_blend_q10 = 1000;
            if(normal_offset_mode)
            {
                int16 normal_width = (MC_IMAGE_W * MC_SINGLE_EDGE_NORMAL_WIDTH_PERMILLE + 500) / 1000;
                half_width = (int16)(((int32)half_width * (1000 - parallel_blend_q10)
                    + (int32)normal_width * parallel_blend_q10 + 500) / 1000);
            }
            else if(fixed_offset_mode)
            {
                half_width = (int16)(((int32)half_width * (1000 - parallel_blend_q10)
                    + (int32)parallel_half_width * parallel_blend_q10 + 500) / 1000);
            }
        }
        if(left_missing_rows >= min_rows && g_left_edge[row] <= 2
           && g_right_edge[row] < MC_IMAGE_W - 3)
        {
            if(normal_offset_mode)
            {
                int16 normal_scale = mc_local_edge_normal_scale(row, 1);
                int16 blended_scale = 1000
                    + (int16)(((int32)(normal_scale - 1000) * parallel_blend_q10 + 500) / 1000);
                half_width = (int16)(((int32)half_width * blended_scale + 500) / 1000);
            }
            if(row < bend_knee && left_slope_q10 >= 3)
            {
                int16 anticipation_limit = (MC_IMAGE_W * MC_SINGLE_EDGE_MAX_PREVIEW_RATIO) / 100;
                int16 distance = bend_knee - row;
                anticipation = (int16)(((int32)left_slope_q10 * MC_SINGLE_EDGE_BEND_GAIN
                    * distance * distance + 500) / 1000);
                if(anticipation_limit > MC_SINGLE_EDGE_MAX_PREVIEW)
                {
                    anticipation_limit = MC_SINGLE_EDGE_MAX_PREVIEW;
                }
                if(anticipation > anticipation_limit) anticipation = anticipation_limit;
                anticipation = (int16)(((int32)anticipation
                    * (1000 - parallel_blend_q10) + 500) / 1000);
            }
            g_fallback_left[row] = clamp_i16(
                g_right_edge[row] - half_width - anticipation, 0, MC_IMAGE_W - 1);
            g_fallback_valid[row] = 1;
        }
        else if(right_missing_rows >= min_rows && g_right_edge[row] >= MC_IMAGE_W - 3
                && g_left_edge[row] > 2)
        {
            if(normal_offset_mode)
            {
                int16 normal_scale = mc_local_edge_normal_scale(row, 0);
                int16 blended_scale = 1000
                    + (int16)(((int32)(normal_scale - 1000) * parallel_blend_q10 + 500) / 1000);
                half_width = (int16)(((int32)half_width * blended_scale + 500) / 1000);
            }
            if(row < bend_knee && right_slope_q10 >= 3)
            {
                int16 anticipation_limit = (MC_IMAGE_W * MC_SINGLE_EDGE_MAX_PREVIEW_RATIO) / 100;
                int16 distance = bend_knee - row;
                anticipation = (int16)(((int32)right_slope_q10 * MC_SINGLE_EDGE_BEND_GAIN
                    * distance * distance + 500) / 1000);
                if(anticipation_limit > MC_SINGLE_EDGE_MAX_PREVIEW)
                {
                    anticipation_limit = MC_SINGLE_EDGE_MAX_PREVIEW;
                }
                if(anticipation > anticipation_limit) anticipation = anticipation_limit;
                anticipation = (int16)(((int32)anticipation
                    * (1000 - parallel_blend_q10) + 500) / 1000);
            }
            g_fallback_left[row] = clamp_i16(
                g_left_edge[row] + half_width + anticipation, 0, MC_IMAGE_W - 1);
            g_fallback_valid[row] = 1;
        }
        if(g_fallback_valid[row])
        {
            g_center_line[row] = g_fallback_left[row];
            g_row_confidence[row] = 0.62f;
        }
    }

    /* A bend can first appear in the far image as one clipped boundary.
       Accept it only when the upper topology is clean and paired edges resume
       immediately below, so crossroad branches cannot become steering hints. */
    {
        int16 ambiguous_rows = 0;
        int16 upper_white_rows = 0;
        int16 best_score = -1;
        int16 best_start = -1;
        int16 best_end = -1;
        int16 best_side = 0;
        int16 best_approach = MC_IMAGE_W / 2;
        int16 row = 0;

        for(int16 index = 0; index < (MC_IMAGE_H * 2) / 3; index++)
        {
            if(g_candidate_count[index] >= 2) ambiguous_rows++;
            if(g_road_count[index] >= (MC_IMAGE_W * 90) / 100) upper_white_rows++;
        }

        if(ambiguous_rows < 3 && upper_white_rows < 5)
        {
            while(row < start)
            {
                int16 side = 0;
                int16 run_start;
                int16 run_end;
                if(g_raw_valid[row] && g_edge_valid[row]
                   && g_road_count[row] >= MC_LINE_VALID_MIN_WIDTH)
                {
                    uint8 left_missing = (g_left_edge[row] <= 2
                        && g_right_edge[row] < MC_IMAGE_W - 3) ? 1 : 0;
                    uint8 right_missing = (g_right_edge[row] >= MC_IMAGE_W - 3
                        && g_left_edge[row] > 2) ? 1 : 0;
                    if(left_missing != right_missing) side = left_missing ? -1 : 1;
                }
                if(side == 0)
                {
                    row++;
                    continue;
                }

                run_start = row;
                while(row < start)
                {
                    int16 current_side = 0;
                    if(g_raw_valid[row] && g_edge_valid[row]
                       && g_road_count[row] >= MC_LINE_VALID_MIN_WIDTH)
                    {
                        uint8 left_missing = (g_left_edge[row] <= 2
                            && g_right_edge[row] < MC_IMAGE_W - 3) ? 1 : 0;
                        uint8 right_missing = (g_right_edge[row] >= MC_IMAGE_W - 3
                            && g_left_edge[row] > 2) ? 1 : 0;
                        if(left_missing != right_missing) current_side = left_missing ? -1 : 1;
                    }
                    if(current_side != side) break;
                    row++;
                }
                run_end = row - 1;

                if(run_end - run_start + 1 >= ((MC_IMAGE_H / 30) > 4 ? MC_IMAGE_H / 30 : 4))
                {
                    int16 paired_count = 0;
                    int32 approach_sum = 0;
                    int16 search_end = run_end + ((MC_IMAGE_H / 10) > 10 ? MC_IMAGE_H / 10 : 10) + 1;
                    if(search_end > MC_IMAGE_H) search_end = MC_IMAGE_H;
                    for(int16 index = run_end + 1; index < search_end && paired_count < 8; index++)
                    {
                        if(g_edge_valid[index] && g_left_edge[index] > 2
                           && g_right_edge[index] < MC_IMAGE_W - 3)
                        {
                            approach_sum += (g_left_edge[index] + g_right_edge[index]) / 2;
                            paired_count++;
                        }
                    }
                    if(paired_count >= ((MC_IMAGE_H / 24) > 5 ? MC_IMAGE_H / 24 : 5))
                    {
                        int16 approach = (int16)(approach_sum / paired_count);
                        int16 run_length = run_end - run_start + 1;
                        int16 far_count = run_length / 3;
                        int32 far_sum = 0;
                        int16 previous = 0;
                        int16 reversals = 0;
                        int16 displacement;
                        int16 abs_displacement;
                        if(far_count < 2) far_count = 2;
                        for(int16 index = run_start; index <= run_end; index++)
                        {
                            int16 calibrated = (int16)(((int32)MC_IMAGE_W * 65) / 1000
                                + ((int32)MC_IMAGE_W * 370 * index) / (1000 * (MC_IMAGE_H - 1)));
                            int16 target = (side < 0)
                                ? g_right_edge[index] - calibrated
                                : g_left_edge[index] + calibrated;
                            target = clamp_i16(target, 0, MC_IMAGE_W - 1);
                            if(index - run_start < far_count) far_sum += target;
                            if(index > run_start)
                            {
                                int16 step = target - previous;
                                if(step != 0 && ((step > 0) == (side > 0))) reversals++;
                            }
                            previous = target;
                        }
                        displacement = (int16)(far_sum / far_count) - approach;
                        abs_displacement = displacement < 0 ? -displacement : displacement;
                        if(abs_displacement >= ((MC_IMAGE_W / 30) > 6 ? MC_IMAGE_W / 30 : 6)
                           && abs_displacement <= MC_IMAGE_W / 3
                           && reversals <= ((run_length / 2) > 2 ? run_length / 2 : 2))
                        {
                            int16 score = abs_displacement * 4 + run_length;
                            if(score > best_score)
                            {
                                best_score = score;
                                best_start = run_start;
                                best_end = run_end;
                                best_side = side;
                                best_approach = approach;
                            }
                        }
                    }
                }
            }
        }

        if(best_start >= 0)
        {
            int16 run_length = best_end - best_start + 1;
            int16 far_count = run_length / 3;
            int32 far_sum = 0;
            if(far_count < 2) far_count = 2;
            for(int16 index = best_start; index <= best_end; index++)
            {
                int16 calibrated = (int16)(((int32)MC_IMAGE_W * 65) / 1000
                    + ((int32)MC_IMAGE_W * 370 * index) / (1000 * (MC_IMAGE_H - 1)));
                int16 target = (best_side < 0)
                    ? g_right_edge[index] - calibrated
                    : g_left_edge[index] + calibrated;
                target = clamp_i16(target, 0, MC_IMAGE_W - 1);
                g_fallback_left[index] = target;
                g_fallback_valid[index] = 1;
                g_center_line[index] = target;
                g_row_confidence[index] = 0.62f;
                if(index - best_start < far_count) far_sum += target;
            }
            g_far_turn_hint = (int16)(((far_sum / far_count) - best_approach) * 30 / 100);
            g_far_turn_hint = clamp_i16(g_far_turn_hint, -5, 5);
            g_far_turn_active = 1;
        }
    }
}

static uint8 mc_enforce_single_edge_center(void)
{
    uint8 active = 0;
    for(int16 row = 0; row < MC_IMAGE_H; row++)
    {
        if(!g_fallback_valid[row]) continue;
        g_center_line[row] = clamp_i16(
            (g_center_line[row] + g_fallback_left[row] * 4) / 5,
            0, MC_IMAGE_W - 1);
        g_row_confidence[row] = 0.62f;
        active = 1;
    }
    return active;
}

static void mc_enforce_parallel_single_edge(void)
{
    for(int16 row = g_parallel_single_edge_start; row < MC_IMAGE_H; row++)
    {
        int16 target;
        if(!g_fallback_valid[row]) continue;
        target = clamp_i16(g_fallback_left[row],
            g_center_line[row] - MC_SINGLE_EDGE_HARD_STEP,
            g_center_line[row] + MC_SINGLE_EDGE_HARD_STEP);
        g_center_line[row] = clamp_i16(target, 0, MC_IMAGE_W - 1);
        g_row_confidence[row] = 0.62f;
    }
}

static void mc_enforce_single_edge_safety(void)
{
    int16 minimum_gap = (MC_IMAGE_W * MC_SINGLE_EDGE_SAFE_GAP_PERCENT + 50) / 100;
    for(int16 row = MC_IMAGE_H / 3; row < MC_IMAGE_H; row++)
    {
        int16 value;
        if(!g_fallback_valid[row]) continue;
        value = g_center_line[row];
        if(g_left_edge[row] <= 2 && g_right_edge[row] < MC_IMAGE_W - 3)
        {
            int16 maximum = g_right_edge[row] - minimum_gap;
            if(value > maximum) value = maximum;
        }
        else if(g_right_edge[row] >= MC_IMAGE_W - 3 && g_left_edge[row] > 2)
        {
            int16 minimum = g_left_edge[row] + minimum_gap;
            if(value < minimum) value = minimum;
        }
        g_center_line[row] = clamp_i16(value, 0, MC_IMAGE_W - 1);
    }
}

static int16 mc_local_edge_normal_scale(int16 row, uint8 right_edge_visible)
{
    int16 start = row - MC_SINGLE_EDGE_NORMAL_RADIUS;
    int16 end = row + MC_SINGLE_EDGE_NORMAL_RADIUS;
    int16 first = -1;
    int16 last = -1;
    int16 slope_q10;
    if(start < 0) start = 0;
    if(end >= MC_IMAGE_H) end = MC_IMAGE_H - 1;
    for(int16 index = start; index <= end; index++)
    {
        uint8 usable = right_edge_visible
            ? (g_left_edge[index] <= 2 && g_right_edge[index] < MC_IMAGE_W - 3)
            : (g_right_edge[index] >= MC_IMAGE_W - 3 && g_left_edge[index] > 2);
        if(!usable) continue;
        if(first < 0) first = index;
        last = index;
    }
    if(first < 0 || last <= first) return 1000;
    {
        int16 first_x = right_edge_visible ? g_right_edge[first] : g_left_edge[first];
        int16 last_x = right_edge_visible ? g_right_edge[last] : g_left_edge[last];
        int16 delta = last_x - first_x;
        if(delta < 0) delta = -delta;
        slope_q10 = (int16)(((int32)delta * 1000) / (last - first));
    }
    if(slope_q10 > 1350) slope_q10 = 1350;
    if(slope_q10 <= 250) return 1030;
    if(slope_q10 <= 500) return 1118;
    if(slope_q10 <= 750) return 1250;
    if(slope_q10 <= 1000) return 1414;
    if(slope_q10 <= 1250) return 1600;
    return 1680;
}

static void mc_enforce_far_turn_entry(void)
{
    int16 far_end = MC_IMAGE_H / 3;
    int16 last_row = -1;
    for(int16 row = 0; row < far_end; row++)
    {
        int32 target_sum = 0;
        int16 target_count = 0;
        int16 target;
        if(!g_fallback_valid[row]) continue;
        for(int16 index = row - 1; index <= row + 1; index++)
        {
            if(index >= 0 && index < far_end && g_fallback_valid[index])
            {
                target_sum += g_fallback_left[index];
                target_count++;
            }
        }
        target = (int16)(target_sum / target_count);
        g_center_line[row] = clamp_i16(
            (g_center_line[row] + target * 4) / 5, 0, MC_IMAGE_W - 1);
        if(g_row_confidence[row] > 0.58f) g_row_confidence[row] = 0.58f;
        last_row = row;
    }

    if(last_row >= 0)
    {
        int16 next_value = g_center_line[(last_row + 1 < MC_IMAGE_H) ? last_row + 1 : last_row];
        for(int16 row = last_row; row >= 0 && g_fallback_valid[row]; row--)
        {
            g_center_line[row] = clamp_i16(g_center_line[row], next_value - 4, next_value + 4);
            next_value = g_center_line[row];
        }
    }
}

static int16 mc_center_road_visible_start(void)
{
    int16 far_end = (MC_IMAGE_H * 2) / 5;
    int16 blackout_rows = MC_IMAGE_H / 30;
    int16 unsupported = 0;
    if(far_end < 12) far_end = 12;
    if(far_end > MC_IMAGE_H) far_end = MC_IMAGE_H;
    if(blackout_rows < 4) blackout_rows = 4;

    for(int16 row = far_end - 1; row >= 0; row--)
    {
        uint8 supported = 0;
        int16 center = g_center_line[row];
        for(uint8 index = 0; index < g_candidate_count[row]; index++)
        {
            if(center >= g_candidate_left[row][index] - 1
               && center <= g_candidate_right[row][index] + 1)
            {
                supported = 1;
                break;
            }
        }
        if(supported)
        {
            unsupported = 0;
            continue;
        }
        unsupported++;
        if(unsupported >= blackout_rows) return row + unsupported;
    }
    return 0;
}

static void mc_regularize_single_edge_control_path(void)
{
    const int16 start = MC_IMAGE_H / 3;
    const int16 count = MC_IMAGE_H - start;
    int16 far_end = (MC_IMAGE_H * 2) / 5;
    float sw = 0.0f, st = 0.0f, stt = 0.0f, sx = 0.0f, stx = 0.0f;
    float matrix[3][3] = {{0.0f, 0.0f, 0.0f},
                          {0.0f, 0.0f, 0.0f},
                          {0.0f, 0.0f, 0.0f}};
    float vector[3] = {0.0f, 0.0f, 0.0f};
    float linear[3] = {0.0f, 0.0f, 0.0f};
    float quadratic[3] = {0.0f, 0.0f, 0.0f};
    float model[3] = {0.0f, 0.0f, 0.0f};
    float linear_error = 0.0f;
    float quadratic_error = 0.0f;
    float determinant;
    uint8 use_quadratic = 0;

    if(count < 12) return;
    if(far_end < 12) far_end = 12;

    for(int16 row = start; row < MC_IMAGE_H; row++)
    {
        float confidence = g_row_confidence[row];
        float weight = confidence * confidence;
        float t = (2.0f * (float)(row - start) / (float)(count - 1)) - 1.0f;
        float basis[3] = {1.0f, t, t * t};
        if(weight < 0.12f) weight = 0.12f;
        sw += weight;
        st += weight * t;
        stt += weight * t * t;
        sx += weight * (float)g_center_line[row];
        stx += weight * t * (float)g_center_line[row];
        for(int16 i = 0; i < 3; i++)
        {
            vector[i] += weight * basis[i] * (float)g_center_line[row];
            for(int16 j = 0; j < 3; j++) matrix[i][j] += weight * basis[i] * basis[j];
        }
    }

    determinant = sw * stt - st * st;
    if(determinant < 0.00001f) return;
    linear[0] = (sx * stt - stx * st) / determinant;
    linear[1] = (sw * stx - st * sx) / determinant;
    if(!mc_solve_3x3(matrix, vector, quadratic)) return;

    for(int16 row = start; row < MC_IMAGE_H; row++)
    {
        float confidence = g_row_confidence[row];
        float weight = confidence * confidence;
        float t = (2.0f * (float)(row - start) / (float)(count - 1)) - 1.0f;
        float line_value = linear[0] + linear[1] * t;
        float curve_value = quadratic[0] + quadratic[1] * t + quadratic[2] * t * t;
        float line_delta = (float)g_center_line[row] - line_value;
        float curve_delta = (float)g_center_line[row] - curve_value;
        if(weight < 0.12f) weight = 0.12f;
        linear_error += weight * line_delta * line_delta;
        quadratic_error += weight * curve_delta * curve_delta;
    }
    linear_error /= sw;
    quadratic_error /= sw;
    if(quadratic_error < linear_error * MC_SINGLE_EDGE_CURVE_RATIO
       && (quadratic[1] - 2.0f * quadratic[2])
          * (quadratic[1] + 2.0f * quadratic[2]) >= 0.0f)
    {
        model[0] = quadratic[0];
        model[1] = quadratic[1];
        model[2] = quadratic[2];
        use_quadratic = 1;
    }
    if(!use_quadratic)
    {
        model[0] = linear[0];
        model[1] = linear[1];
        model[2] = 0.0f;
    }

    for(int16 row = start; row < MC_IMAGE_H; row++)
    {
        float confidence = g_row_confidence[row];
        float t = (2.0f * (float)(row - start) / (float)(count - 1)) - 1.0f;
        float fitted = model[0] + model[1] * t + model[2] * t * t;
        float blend;
        int16 fitted_value = (int16)(fitted >= 0.0f ? fitted + 0.5f : fitted - 0.5f);
        fitted_value = clamp_i16(fitted_value, g_left_edge[row], g_right_edge[row]);
        if(row < (MC_IMAGE_H * 2) / 3)
        {
            blend = (confidence <= 0.65f) ? MC_SINGLE_EDGE_MID_BLEND : 0.18f;
        }
        else
        {
            blend = (confidence <= 0.65f) ? MC_SINGLE_EDGE_NEAR_BLEND : 0.02f;
        }
        {
            float value = (float)g_center_line[row] * (1.0f - blend)
                        + (float)fitted_value * blend;
            int16 rounded = (int16)(value >= 0.0f ? value + 0.5f : value - 0.5f);
            g_center_line[row] = clamp_i16(rounded, g_left_edge[row], g_right_edge[row]);
        }
    }

    /* The top is predictive only: continue the smooth control model instead of
       letting a clipped or disconnected distant edge create an S-shaped path. */
    for(int16 row = 0; row < far_end; row++)
    {
        float t = (2.0f * (float)(row - start) / (float)(count - 1)) - 1.0f;
        float predicted = model[0] + model[1] * t + model[2] * t * t;
        float residual = (float)g_center_line[row] - predicted;
        float blend;
        uint8 edge_clipped = (g_left_edge[row] <= 1
            || g_right_edge[row] >= MC_IMAGE_W - 2) ? 1 : 0;
        if(residual < 0.0f) residual = -residual;
        if(!edge_clipped && g_row_confidence[row] >= 0.85f && residual <= 10.0f) continue;
        blend = (row < far_end / 2) ? 0.85f : 0.60f;
        if(residual < 8.0f) blend *= 0.35f;
        {
            float value = (float)g_center_line[row] * (1.0f - blend) + predicted * blend;
            int16 rounded = (int16)(value >= 0.0f ? value + 0.5f : value - 0.5f);
            if(g_previous_center_valid)
            {
                rounded = clamp_i16(rounded, g_previous_center[row] - 8,
                                    g_previous_center[row] + 8);
            }
            g_center_line[row] = clamp_i16(rounded, 0, MC_IMAGE_W - 1);
            if(g_row_confidence[row] > 0.55f) g_row_confidence[row] = 0.55f;
        }
    }
}

static void mc_limit_center_shape(void)
{
    static int16 forward[MC_IMAGE_H];
    static int16 backward[MC_IMAGE_H];
    int16 far_end = (MC_IMAGE_H * 2) / 5;

    for(int16 row = 0; row < MC_IMAGE_H; row++)
    {
        forward[row] = g_center_line[row];
        backward[row] = g_center_line[row];
    }
    for(int16 row = 1; row < MC_IMAGE_H; row++)
    {
        forward[row] = clamp_i16(forward[row], forward[row - 1] - 6, forward[row - 1] + 6);
    }
    for(int16 row = MC_IMAGE_H - 2; row >= 0; row--)
    {
        backward[row] = clamp_i16(backward[row], backward[row + 1] - 6, backward[row + 1] + 6);
    }
    for(int16 row = 0; row < MC_IMAGE_H; row++)
    {
        int16 center = (forward[row] + backward[row]) / 2;
        g_center_line[row] = (row < far_end)
            ? clamp_i16(center, 0, MC_IMAGE_W - 1)
            : clamp_i16(center, g_left_edge[row], g_right_edge[row]);
    }
}

static void mc_limit_center_temporal(void)
{
    if(!g_previous_center_valid) return;

    for(int16 row = 0; row < MC_IMAGE_H; row++)
    {
        int16 original = g_center_line[row];
        g_center_line[row] = clamp_i16(original,
            g_previous_center[row] - 10, g_previous_center[row] + 10);
        g_center_line[row] = clamp_i16(g_center_line[row], 0, MC_IMAGE_W - 1);
        if(g_center_line[row] != original && g_row_confidence[row] > 0.45f)
        {
            g_row_confidence[row] = 0.45f;
        }
    }
}

static uint8 mc_mark_near_whiteout(void)
{
    int16 near_start = (MC_IMAGE_H * 2) / 5;
    int16 white_limit = (MC_IMAGE_W * 90) / 100;
    int16 detected_rows = 0;
    int16 min_rows = MC_IMAGE_H / 16;
    if(min_rows < 7) min_rows = 7;

    for(int16 row = 0; row < MC_IMAGE_H; row++)
    {
        g_whiteout_row[row] = 0;
        if(row >= near_start && g_road_count[row] >= white_limit
           && g_left_edge[row] <= 2 && g_right_edge[row] >= MC_IMAGE_W - 3)
        {
            g_whiteout_row[row] = 1;
            if(g_row_confidence[row] > 0.05f) g_row_confidence[row] = 0.05f;
            detected_rows++;
        }
    }
    return (detected_rows >= min_rows) ? 1 : 0;
}

static void mc_apply_whiteout_history(uint8 detected)
{
    int16 near_start = (MC_IMAGE_H * 2) / 5;

    if(detected)
    {
        if(!g_whiteout_active)
        {
            for(int16 row = 0; row < MC_IMAGE_H; row++)
            {
                g_whiteout_reference[row] = g_previous_center_valid
                    ? g_previous_center[row] : g_center_line[row];
            }
        }
        g_whiteout_active = 1;
        g_whiteout_recovery_frames = 0;
    }
    else if(g_whiteout_active)
    {
        if(g_whiteout_recovery_frames < 3) g_whiteout_recovery_frames++;
        if(g_whiteout_recovery_frames >= 3)
        {
            g_whiteout_active = 0;
        }
    }

    if(!g_whiteout_active) return;
    for(int16 row = near_start; row < MC_IMAGE_H; row++)
    {
        float progress;
        float smooth_progress;
        float reference_weight;
        float predicted;
        int16 rounded;
        if(!g_whiteout_row[row]) continue;
        progress = (float)(row - near_start) / (float)(MC_IMAGE_H - 1 - near_start);
        smooth_progress = progress * progress * (3.0f - 2.0f * progress);
        reference_weight = 0.90f * smooth_progress;
        predicted = (float)g_whiteout_reference[row] * reference_weight
            + (float)g_center_line[row] * (1.0f - reference_weight);
        rounded = (int16)(predicted >= 0.0f ? predicted + 0.5f : predicted - 0.5f);
        g_center_line[row] = clamp_i16(rounded, 0, MC_IMAGE_W - 1);
        g_row_confidence[row] = 0.25f;
    }
}

static uint8 mc_solve_3x3(float matrix[3][3], float vector[3], float result[3])
{
    float augmented[3][4];

    for(int16 row = 0; row < 3; row++)
    {
        for(int16 col = 0; col < 3; col++) augmented[row][col] = matrix[row][col];
        augmented[row][3] = vector[row];
    }

    for(int16 pivot = 0; pivot < 3; pivot++)
    {
        int16 best = pivot;
        float best_abs = augmented[pivot][pivot];
        if(best_abs < 0.0f) best_abs = -best_abs;

        for(int16 row = pivot + 1; row < 3; row++)
        {
            float value_abs = augmented[row][pivot];
            if(value_abs < 0.0f) value_abs = -value_abs;
            if(value_abs > best_abs)
            {
                best = row;
                best_abs = value_abs;
            }
        }
        if(best_abs < 0.00001f) return 0;

        if(best != pivot)
        {
            for(int16 col = pivot; col < 4; col++)
            {
                float temp = augmented[pivot][col];
                augmented[pivot][col] = augmented[best][col];
                augmented[best][col] = temp;
            }
        }

        {
            float divisor = augmented[pivot][pivot];
            for(int16 col = pivot; col < 4; col++) augmented[pivot][col] /= divisor;
        }
        for(int16 row = 0; row < 3; row++)
        {
            float factor;
            if(row == pivot) continue;
            factor = augmented[row][pivot];
            for(int16 col = pivot; col < 4; col++)
            {
                augmented[row][col] -= factor * augmented[pivot][col];
            }
        }
    }

    for(int16 row = 0; row < 3; row++) result[row] = augmented[row][3];
    return 1;
}

static void mc_regularize_center_path(void)
{
    static float base_weight[MC_IMAGE_H];
    static float weight[MC_IMAGE_H];
    static float residual[MC_IMAGE_H];
    static int16 forward[MC_IMAGE_H];
    static int16 backward[MC_IMAGE_H];
    float coefficients[3] = {0.0f, 0.0f, 0.0f};
    const int16 max_step = 6;
    int16 residual_count = 0;

    for(int16 row = 0; row < MC_IMAGE_H; row++)
    {
        float conf = g_row_confidence[row];
        base_weight[row] = (conf >= 0.20f) ? conf * conf : 0.0f;
        weight[row] = base_weight[row];
    }

    for(int16 iteration = 0; iteration < 4; iteration++)
    {
        float matrix[3][3] = {{0.0f, 0.0f, 0.0f},
                              {0.0f, 0.0f, 0.0f},
                              {0.0f, 0.0f, 0.0f}};
        float vector[3] = {0.0f, 0.0f, 0.0f};

        for(int16 row = 0; row < MC_IMAGE_H; row++)
        {
            float t;
            float basis[3];
            if(weight[row] <= 0.0f) continue;
            t = (2.0f * (float)row / (float)(MC_IMAGE_H - 1)) - 1.0f;
            basis[0] = 1.0f;
            basis[1] = t;
            basis[2] = t * t;
            for(int16 i = 0; i < 3; i++)
            {
                vector[i] += weight[row] * basis[i] * (float)g_center_line[row];
                for(int16 j = 0; j < 3; j++)
                {
                    matrix[i][j] += weight[row] * basis[i] * basis[j];
                }
            }
        }
        if(!mc_solve_3x3(matrix, vector, coefficients)) return;

        residual_count = 0;
        for(int16 row = 0; row < MC_IMAGE_H; row++)
        {
            float t;
            float fitted;
            float error;
            if(base_weight[row] <= 0.0f) continue;
            t = (2.0f * (float)row / (float)(MC_IMAGE_H - 1)) - 1.0f;
            fitted = coefficients[0] + coefficients[1] * t + coefficients[2] * t * t;
            error = (float)g_center_line[row] - fitted;
            if(error < 0.0f) error = -error;
            residual[residual_count++] = error;
        }
        if(iteration == 3 || residual_count == 0) continue;

        for(int16 i = 1; i < residual_count; i++)
        {
            float value = residual[i];
            int16 j = i - 1;
            while(j >= 0 && residual[j] > value)
            {
                residual[j + 1] = residual[j];
                j--;
            }
            residual[j + 1] = value;
        }
        {
            float scale = residual[residual_count / 2] * 2.5f;
            if(scale < 4.0f) scale = 4.0f;
            for(int16 row = 0; row < MC_IMAGE_H; row++)
            {
                float t;
                float fitted;
                float error;
                float robust = 1.0f;
                if(base_weight[row] <= 0.0f)
                {
                    weight[row] = 0.0f;
                    continue;
                }
                t = (2.0f * (float)row / (float)(MC_IMAGE_H - 1)) - 1.0f;
                fitted = coefficients[0] + coefficients[1] * t + coefficients[2] * t * t;
                error = (float)g_center_line[row] - fitted;
                if(error < 0.0f) error = -error;
                if(error > scale) robust = scale / error;
                weight[row] = base_weight[row] * robust;
            }
        }
    }

    /* A single visible lane segment cannot reverse curvature inside one frame. */
    if((coefficients[1] - 2.0f * coefficients[2])
       * (coefficients[1] + 2.0f * coefficients[2]) < 0.0f)
    {
        float curve_abs = coefficients[2];
        if(curve_abs < 0.0f) curve_abs = -curve_abs;
        if(curve_abs > 6.0f)
        {
            float sw = 0.0f, st = 0.0f, stt = 0.0f, sx = 0.0f, stx = 0.0f;
            for(int16 row = 0; row < MC_IMAGE_H; row++)
            {
                float t;
                if(weight[row] <= 0.0f) continue;
                t = (2.0f * (float)row / (float)(MC_IMAGE_H - 1)) - 1.0f;
                sw += weight[row];
                st += weight[row] * t;
                stt += weight[row] * t * t;
                sx += weight[row] * (float)g_center_line[row];
                stx += weight[row] * t * (float)g_center_line[row];
            }
            {
                float determinant = sw * stt - st * st;
                float determinant_abs = determinant;
                if(determinant_abs < 0.0f) determinant_abs = -determinant_abs;
                if(determinant_abs > 0.00001f)
                {
                    coefficients[0] = (sx * stt - stx * st) / determinant;
                    coefficients[1] = (sw * stx - st * sx) / determinant;
                    coefficients[2] = 0.0f;
                }
            }
        }
    }

    for(int16 row = 0; row < MC_IMAGE_H; row++)
    {
        float conf = g_row_confidence[row];
        float blend = (conf >= 0.85f) ? 0.35f : ((conf >= 0.60f) ? 0.60f : 0.85f);
        float t = (2.0f * (float)row / (float)(MC_IMAGE_H - 1)) - 1.0f;
        float fitted = coefficients[0] + coefficients[1] * t + coefficients[2] * t * t;
        float value = (float)g_center_line[row] * (1.0f - blend) + fitted * blend;
        int16 rounded = (int16)(value >= 0.0f ? value + 0.5f : value - 0.5f);
        g_center_line[row] = clamp_i16(rounded, g_left_edge[row], g_right_edge[row]);
        forward[row] = g_center_line[row];
        backward[row] = g_center_line[row];
    }

    {
        int16 far_end = (MC_IMAGE_H * 2) / 5;
        int16 support_count = 0;
        int16 predicted_far_rows = 0;
        float sw = 0.0f, st = 0.0f, stt = 0.0f, sx = 0.0f, stx = 0.0f;
        float linear[3] = {0.0f, 0.0f, 0.0f};
        float quadratic[3] = {0.0f, 0.0f, 0.0f};
        float model[3] = {0.0f, 0.0f, 0.0f};
        float determinant;
        float linear_error = 0.0f;
        float quadratic_error = 0.0f;

        if(far_end < 12) far_end = 12;
        for(int16 row = 0; row < MC_IMAGE_H; row++)
        {
            if(row >= far_end && g_row_confidence[row] >= 0.55f)
            {
                float t = (2.0f * (float)row / (float)(MC_IMAGE_H - 1)) - 1.0f;
                weight[row] = g_row_confidence[row] * g_row_confidence[row];
                sw += weight[row];
                st += weight[row] * t;
                stt += weight[row] * t * t;
                sx += weight[row] * (float)g_center_line[row];
                stx += weight[row] * t * (float)g_center_line[row];
                support_count++;
            }
            else
            {
                weight[row] = 0.0f;
            }
        }
        determinant = sw * stt - st * st;
        if(support_count >= ((MC_IMAGE_H / 8) > 12 ? (MC_IMAGE_H / 8) : 12)
           && determinant > 0.00001f)
        {
            float matrix[3][3] = {{0.0f, 0.0f, 0.0f},
                                  {0.0f, 0.0f, 0.0f},
                                  {0.0f, 0.0f, 0.0f}};
            float vector[3] = {0.0f, 0.0f, 0.0f};
            float derivative_top;
            float derivative_bottom;
            uint8 use_quadratic = 0;

            linear[0] = (sx * stt - stx * st) / determinant;
            linear[1] = (sw * stx - st * sx) / determinant;
            for(int16 row = 0; row < MC_IMAGE_H; row++)
            {
                float t;
                float basis[3];
                if(weight[row] <= 0.0f) continue;
                t = (2.0f * (float)row / (float)(MC_IMAGE_H - 1)) - 1.0f;
                basis[0] = 1.0f;
                basis[1] = t;
                basis[2] = t * t;
                for(int16 i = 0; i < 3; i++)
                {
                    vector[i] += weight[row] * basis[i] * (float)g_center_line[row];
                    for(int16 j = 0; j < 3; j++)
                    {
                        matrix[i][j] += weight[row] * basis[i] * basis[j];
                    }
                }
            }
            if(mc_solve_3x3(matrix, vector, quadratic))
            {
                for(int16 row = 0; row < MC_IMAGE_H; row++)
                {
                    float t;
                    float line_value;
                    float curve_value;
                    float line_error;
                    float curve_error;
                    if(weight[row] <= 0.0f) continue;
                    t = (2.0f * (float)row / (float)(MC_IMAGE_H - 1)) - 1.0f;
                    line_value = linear[0] + linear[1] * t;
                    curve_value = quadratic[0] + quadratic[1] * t + quadratic[2] * t * t;
                    line_error = (float)g_center_line[row] - line_value;
                    curve_error = (float)g_center_line[row] - curve_value;
                    linear_error += weight[row] * line_error * line_error;
                    quadratic_error += weight[row] * curve_error * curve_error;
                }
                linear_error /= sw;
                quadratic_error /= sw;
                derivative_top = quadratic[1] - 2.0f * quadratic[2];
                derivative_bottom = quadratic[1] + 2.0f * quadratic[2];
                if(quadratic_error < linear_error * 0.72f
                   && derivative_top * derivative_bottom >= 0.0f)
                {
                    model[0] = quadratic[0];
                    model[1] = quadratic[1];
                    model[2] = quadratic[2];
                    use_quadratic = 1;
                }
                if(!use_quadratic)
                {
                    model[0] = linear[0];
                    model[1] = linear[1];
                    model[2] = 0.0f;
                }
                if((use_quadratic ? quadratic_error : linear_error) <= 100.0f)
                {
                    for(int16 row = 0; row < far_end; row++)
                    {
                        float t = (2.0f * (float)row / (float)(MC_IMAGE_H - 1)) - 1.0f;
                        float predicted = model[0] + model[1] * t + model[2] * t * t;
                        float residual = (float)g_center_line[row] - predicted;
                        float blend;
                        uint8 edge_clipped = (g_left_edge[row] <= 1
                            || g_right_edge[row] >= MC_IMAGE_W - 2) ? 1 : 0;
                        if(residual < 0.0f) residual = -residual;
                        if(!edge_clipped && g_row_confidence[row] >= 0.85f && residual <= 10.0f)
                        {
                            continue;
                        }
                        blend = (row < far_end / 2) ? 0.85f : 0.60f;
                        if(residual < 8.0f) blend *= 0.35f;
                        {
                            float value = (float)g_center_line[row] * (1.0f - blend) + predicted * blend;
                            int16 rounded = (int16)(value >= 0.0f ? value + 0.5f : value - 0.5f);
                            if(g_previous_center_valid)
                            {
                                rounded = clamp_i16(rounded, g_previous_center[row] - 8,
                                                    g_previous_center[row] + 8);
                            }
                            g_center_line[row] = clamp_i16(rounded, 0, MC_IMAGE_W - 1);
                            forward[row] = g_center_line[row];
                            backward[row] = g_center_line[row];
                            if(g_row_confidence[row] > 0.55f) g_row_confidence[row] = 0.55f;
                        }
                    }
                    predicted_far_rows = far_end;
                }
            }
        }

        if(g_previous_center_valid)
        {
            for(int16 row = 0; row < far_end; row++)
            {
                g_center_line[row] = clamp_i16(g_center_line[row],
                    g_previous_center[row] - 8, g_previous_center[row] + 8);
                g_center_line[row] = clamp_i16(g_center_line[row], 0, MC_IMAGE_W - 1);
                forward[row] = g_center_line[row];
                backward[row] = g_center_line[row];
                if(g_row_confidence[row] > 0.55f) g_row_confidence[row] = 0.55f;
            }
            predicted_far_rows = far_end;
        }

        for(int16 row = 1; row < MC_IMAGE_H; row++)
        {
            forward[row] = clamp_i16(forward[row], forward[row - 1] - max_step,
                                     forward[row - 1] + max_step);
        }
        for(int16 row = MC_IMAGE_H - 2; row >= 0; row--)
        {
            backward[row] = clamp_i16(backward[row], backward[row + 1] - max_step,
                                      backward[row + 1] + max_step);
        }
        for(int16 row = 0; row < MC_IMAGE_H; row++)
        {
            int16 center = (forward[row] + backward[row]) / 2;
            if(row < predicted_far_rows)
            {
                g_center_line[row] = clamp_i16(center, 0, MC_IMAGE_W - 1);
            }
            else
            {
                g_center_line[row] = clamp_i16(center, g_left_edge[row], g_right_edge[row]);
            }
        }
    }
}

static void mc_update_row_confidence(void)
{
    for(int16 row = 0; row < MC_IMAGE_H; row++)
    {
        int16 width = g_right_edge[row] - g_left_edge[row];
        float conf = 0.0f;

        if(width < MC_LINE_VALID_MIN_WIDTH)
        {
            g_row_confidence[row] = 0.0f;
            continue;
        }

        if(!g_raw_valid[row])
        {
            g_row_confidence[row] = 0.18f;
            continue;
        }

        if(width >= MC_LINE_VALID_MIN_WIDTH)
        {
            conf = g_edge_valid[row] ? 1.0f : 0.42f;
            if(g_road_count[row] >= (MC_IMAGE_W * 70) / 100)
            {
                conf *= 0.55f;
            }
            else if(g_road_count[row] >= (MC_IMAGE_W * 55) / 100)
            {
                conf *= 0.75f;
            }
            if(g_left_edge[row] <= 1 || g_right_edge[row] >= MC_IMAGE_W - 2)
            {
                conf *= 0.82f;
            }
        }
        g_row_confidence[row] = conf;
    }
}

static void mc_update_crossroad_state(uint8 target_detected, uint8 branch_detected)
{
    if(target_detected)
    {
        if(g_crossroad_frame_count < MC_CROSSROAD_CONFIRM_FRAMES)
        {
            g_crossroad_frame_count++;
        }
        g_crossroad_clear_frames = 0;
        if(g_crossroad_frame_count >= MC_CROSSROAD_CONFIRM_FRAMES)
        {
            g_crossroad_active = 1;
            g_crossroad_lock_frames = 0;
        }
    }
    else if(g_crossroad_active)
    {
        if(g_crossroad_lock_frames < 255) g_crossroad_lock_frames++;
        if(!branch_detected)
        {
            if(g_crossroad_clear_frames < 255) g_crossroad_clear_frames++;
        }
        else
        {
            g_crossroad_clear_frames = 0;
        }
        if((g_crossroad_lock_frames >= MC_CROSSROAD_MIN_LOCK_FRAMES
            && g_crossroad_clear_frames >= MC_CROSSROAD_CLEAR_FRAMES)
           || g_crossroad_lock_frames >= MC_CROSSROAD_MAX_BLIND_FRAMES)
        {
            g_crossroad_active = 0;
            g_crossroad_frame_count = 0;
            g_crossroad_lock_frames = 0;
            g_crossroad_clear_frames = 0;
        }
    }
    else if(g_crossroad_frame_count > 0)
    {
        g_crossroad_frame_count--;
    }
}

static uint8 mc_detect_crossroad(void)
{
    static int16 lower_centers[MC_IMAGE_H];
    int16 exit_centers[5];
    int16 lower_start = (MC_IMAGE_H * 2) / 3;
    int16 min_center = MC_IMAGE_W;
    int16 max_center = 0;
    int16 center_count = 0;
    int16 anchor;
    int16 branch_rows = 0;
    int16 pulled_rows = 0;
    int16 min_lower_count = MC_IMAGE_H / 10;
    int16 center_spread_limit = MC_IMAGE_W / 5;
    int16 center_pull_thresh = MC_IMAGE_W / 10;
    int16 exit_count = 0;

    g_crossroad_target_valid = 0;

    if(min_lower_count < 6) min_lower_count = 6;
    if(center_spread_limit < 16) center_spread_limit = 16;
    if(center_pull_thresh < 14) center_pull_thresh = 14;

    for(int16 row = lower_start; row < MC_IMAGE_H; row++)
    {
        if(g_raw_valid[row] && g_row_confidence[row] >= 0.35f
           && g_raw_right[row] - g_raw_left[row] >= MC_LINE_VALID_MIN_WIDTH)
        {
            int16 center = (g_raw_left[row] + g_raw_right[row]) / 2;
            if(center < min_center) min_center = center;
            if(center > max_center) max_center = center;
            lower_centers[center_count] = center;
            center_count++;
        }
    }

    if(center_count < min_lower_count) return 0;
    if(max_center - min_center > center_spread_limit) return 0;
    for(int16 i = 1; i < center_count; i++)
    {
        int16 value = lower_centers[i];
        int16 j = i - 1;
        while(j >= 0 && lower_centers[j] > value)
        {
            lower_centers[j + 1] = lower_centers[j];
            j--;
        }
        lower_centers[j + 1] = value;
    }
    anchor = lower_centers[center_count / 2];
    g_crossroad_anchor = anchor;

    /* A real straight crossroad has a broad all-white band followed by a
       bounded white exit between the first left/right black regions. */
    {
        int16 top_limit = (MC_IMAGE_H * 2) / 3;
        int16 wide_limit = (MC_IMAGE_W * 90) / 100;
        int16 minimum_band = MC_IMAGE_H / 20;
        int16 best_band_start = -1;
        int16 best_band_length = 0;
        int16 band_start = -1;
        if(minimum_band < 6) minimum_band = 6;
        for(int16 row = 0; row <= top_limit; row++)
        {
            uint8 wide = (row < top_limit && g_road_count[row] >= wide_limit) ? 1 : 0;
            if(wide && band_start < 0)
            {
                band_start = row;
            }
            else if(!wide && band_start >= 0)
            {
                int16 length = row - band_start;
                if(length >= minimum_band && length > best_band_length)
                {
                    best_band_start = band_start;
                    best_band_length = length;
                }
                band_start = -1;
            }
        }

        if(best_band_start > 0)
        {
            int16 search_depth = MC_IMAGE_H / 4;
            int16 search_stop;
            int16 misses = 0;
            if(search_depth < 12) search_depth = 12;
            search_stop = best_band_start - search_depth;
            if(search_stop < 0) search_stop = 0;
            for(int16 row = best_band_start - 1; row >= search_stop; row--)
            {
                int16 best_center = -1;
                int16 best_delta = 32767;
                int16 best_width = -1;
                for(uint8 index = 0; index < g_candidate_count[row]; index++)
                {
                    int16 left = g_candidate_left[row][index];
                    int16 right = g_candidate_right[row][index];
                    int16 width = right - left + 1;
                    int16 center = (left + right) / 2;
                    int16 delta = center - anchor;
                    if(delta < 0) delta = -delta;
                    if(left <= 1 || right >= MC_IMAGE_W - 2
                       || width < MC_LINE_VALID_MIN_WIDTH
                       || width > (MC_IMAGE_W * 45) / 100
                       || delta > ((MC_IMAGE_W / 4) > 18 ? (MC_IMAGE_W / 4) : 18))
                    {
                        continue;
                    }
                    if(delta < best_delta || (delta == best_delta && width > best_width))
                    {
                        best_delta = delta;
                        best_width = width;
                        best_center = center;
                    }
                }
                if(best_center >= 0)
                {
                    if(exit_count == 0) g_crossroad_exit_row = row;
                    exit_centers[exit_count++] = best_center;
                    misses = 0;
                    if(exit_count >= 5) break;
                }
                else if(exit_count > 0)
                {
                    misses++;
                    if(misses >= 3) break;
                }
            }
        }

        if(exit_count >= 3)
        {
            for(int16 i = 1; i < exit_count; i++)
            {
                int16 value = exit_centers[i];
                int16 j = i - 1;
                while(j >= 0 && exit_centers[j] > value)
                {
                    exit_centers[j + 1] = exit_centers[j];
                    j--;
                }
                exit_centers[j + 1] = value;
            }
            {
                int16 detected_target = exit_centers[exit_count / 2];
                int16 target_delta = detected_target - g_crossroad_target;
                if(target_delta < 0) target_delta = -target_delta;
                if(g_crossroad_frame_count > 0 && target_delta <= MC_IMAGE_W / 4)
                {
                    g_crossroad_target = (g_crossroad_target * 65 + detected_target * 35 + 50) / 100;
                }
                else
                {
                    g_crossroad_target = detected_target;
                }
            }
            g_crossroad_target_valid = 1;
        }
    }

    for(int16 row = 0; row < (MC_IMAGE_H * 2) / 3; row++)
    {
        if(g_road_count[row] >= (MC_IMAGE_W * 55) / 100)
        {
            branch_rows++;
        }
        if(g_raw_valid[row])
        {
            int16 center = (g_raw_left[row] + g_raw_right[row]) / 2;
            int16 width = g_raw_right[row] - g_raw_left[row];
            int16 delta = center - anchor;
            if(delta < 0) delta = -delta;
            if(width >= (MC_IMAGE_W * 65) / 100) branch_rows++;
            if(delta >= center_pull_thresh) pulled_rows++;
        }
    }

    if(g_crossroad_target_valid) return 1;
    return (branch_rows >= MC_IMAGE_H / 10 && branch_rows >= 8
            && pulled_rows >= MC_IMAGE_H / 20 && pulled_rows >= 5) ? 1 : 0;
}

static void mc_straighten_crossroad_center(void)
{
    int16 anchor = g_crossroad_anchor;
    int16 max_correction = MC_IMAGE_W / 12;
    if(g_crossroad_active)
    {
        int16 exit_row = clamp_i16(g_crossroad_exit_row, 0, MC_IMAGE_H - 1);
        int16 approach_row = (MC_IMAGE_H * 2) / 3;
        int16 span;
        if(approach_row <= exit_row) approach_row = exit_row + 1;
        if(approach_row >= MC_IMAGE_H) approach_row = MC_IMAGE_H - 1;
        span = approach_row - exit_row;
        if(span < 1) span = 1;
        for(int16 row = exit_row; row <= approach_row; row++)
        {
            int16 desired = (int16)(((int32)g_crossroad_target * (approach_row - row)
                + (int32)anchor * (row - exit_row) + span / 2) / span);
            int16 blend = (g_row_confidence[row] < 0.85f) ? 88 : 55;
            int16 value = (int16)(((int32)g_center_line[row] * (100 - blend)
                + (int32)desired * blend + 50) / 100);
            g_center_line[row] = clamp_i16(value, 0, MC_IMAGE_W - 1);
            if(g_row_confidence[row] < 0.62f) g_row_confidence[row] = 0.62f;
            if(g_row_confidence[row] > 0.72f) g_row_confidence[row] = 0.72f;
        }
        return;
    }

    if(max_correction < 10) max_correction = 10;
    for(int16 row = 0; row < (MC_IMAGE_H * 2) / 3; row++)
    {
        int16 delta = g_center_line[row] - anchor;
        int16 pull_thresh = MC_IMAGE_W / 16;
        if(pull_thresh < 8) pull_thresh = 8;
        if(delta < 0) delta = -delta;
        /* Keep the genuine large center shift of a turn. Only trim the
           small branch disturbance that occurs inside a crossroad. */
        if(g_row_confidence[row] < 0.85f
           && delta >= pull_thresh && delta <= max_correction)
        {
            g_center_line[row] = clamp_i16(anchor, g_left_edge[row], g_right_edge[row]);
        }

        delta = g_center_line[row] - anchor;
        if(delta < 0) delta = -delta;
        if(delta >= pull_thresh)
        {
            g_row_confidence[row] *= 0.35f;
        }
        else if(g_row_confidence[row] > 0.72f)
        {
            g_row_confidence[row] = 0.72f;
        }
    }
}

static void mc_enforce_locked_crossroad_straight(void)
{
    int16 band_values[MC_IMAGE_H];
    float sample_rows[MC_IMAGE_H];
    float sample_x[MC_IMAGE_H];
    int16 band_size = MC_IMAGE_H / 8;
    int16 sample_count = 0;
    float mean_row = 0.0f;
    float mean_x = 0.0f;
    float denominator = 0.0f;
    float numerator = 0.0f;
    float robust_slope;
    float robust_intercept;
    int16 exit_row;
    float scene_slope;
    int16 phase_start;
    int16 phase_end;
    float scene_weight;
    float robust_at_exit;
    float desired_at_exit;
    float slope_weight;
    float desired_slope;
    float desired_intercept;

    if(!g_crossroad_active || !g_crossroad_target_valid || MC_IMAGE_H < 2) return;
    if(band_size < 5) band_size = 5;

    for(int16 start = 0; start < MC_IMAGE_H; start += band_size)
    {
        int16 count = MC_IMAGE_H - start;
        if(count > band_size) count = band_size;
        for(int16 index = 0; index < count; index++)
        {
            int16 value = g_center_line[start + index];
            int16 insert = index;
            while(insert > 0 && band_values[insert - 1] > value)
            {
                band_values[insert] = band_values[insert - 1];
                insert--;
            }
            band_values[insert] = value;
        }
        sample_rows[sample_count] = start + (count - 1) * 0.5f;
        sample_x[sample_count] = (float)band_values[count / 2];
        mean_row += sample_rows[sample_count];
        mean_x += sample_x[sample_count];
        sample_count++;
    }
    if(sample_count < 2) return;
    mean_row /= sample_count;
    mean_x /= sample_count;
    for(int16 index = 0; index < sample_count; index++)
    {
        float row_delta = sample_rows[index] - mean_row;
        denominator += row_delta * row_delta;
        numerator += row_delta * (sample_x[index] - mean_x);
    }
    robust_slope = (denominator > 0.0f) ? numerator / denominator : 0.0f;
    robust_intercept = mean_x - robust_slope * mean_row;

    exit_row = clamp_i16(g_crossroad_exit_row, 0, MC_IMAGE_H - 2);
    scene_slope = (float)(g_crossroad_anchor - g_crossroad_target)
        / (MC_IMAGE_H - 1 - exit_row);
    phase_start = MC_IMAGE_H / 6;
    if(phase_start < 1) phase_start = 1;
    phase_end = (MC_IMAGE_H * 3) / 10;
    if(phase_end <= phase_start) phase_end = phase_start + 1;
    scene_weight = (float)(phase_end - exit_row) / (phase_end - phase_start);
    if(scene_weight < 0.0f) scene_weight = 0.0f;
    if(scene_weight > 1.0f) scene_weight = 1.0f;
    robust_at_exit = robust_intercept + robust_slope * exit_row;
    desired_at_exit = g_crossroad_target * scene_weight
        + robust_at_exit * (1.0f - scene_weight);
    slope_weight = scene_weight * scene_weight;
    desired_slope = scene_slope * slope_weight
        + robust_slope * (1.0f - slope_weight);
    desired_intercept = desired_at_exit - desired_slope * exit_row;

    for(int16 row = 0; row < MC_IMAGE_H; row++)
    {
        float desired = desired_intercept + desired_slope * row;
        int16 value = (int16)(desired >= 0.0f ? desired + 0.5f : desired - 0.5f);
        g_center_line[row] = clamp_i16(value, 0, MC_IMAGE_W - 1);
        if(g_row_confidence[row] < 0.68f) g_row_confidence[row] = 0.68f;
        if(g_row_confidence[row] > 0.76f) g_row_confidence[row] = 0.76f;
    }
}
static void mc_image_forward_weight(void)
{
    float near_sum = 0.0f, far_sum = 0.0f;
    float near_weight = 0.0f, far_weight = 0.0f;
    int16 near_start = MC_IMAGE_H - MC_NEAR_ROWS;
    int16 far_start = near_start - MC_NEAR_ROWS;

    if(near_start < 1) near_start = 1;
    if(far_start < 0) far_start = 0;

    for(int16 row = 0; row < MC_IMAGE_H; row++)
    {
        float conf = g_row_confidence[row];
        if(conf < 0.20f) continue;

        if(row >= near_start)
        {
            near_sum += (float)g_center_line[row] * conf;
            near_weight += conf;
        }
        else if(row >= far_start && g_line_valid)
        {
            far_sum += (float)g_center_line[row] * conf;
            far_weight += conf;
        }
    }

    float near_avg;
    float far_avg;
    if(near_weight <= 0.0f && far_weight <= 0.0f)
    {
        near_avg = far_avg = (float)(MC_IMAGE_W / 2);
    }
    else if(near_weight <= 0.0f)
    {
        far_avg = far_sum / far_weight;
        near_avg = far_avg;
    }
    else if(far_weight <= 0.0f)
    {
        near_avg = near_sum / near_weight;
        far_avg = near_avg;
    }
    else
    {
        near_avg = near_sum / near_weight;
        far_avg = far_sum / far_weight;
    }

    g_near_deviation = (int16)((float)(MC_IMAGE_W / 2) - near_avg);
    g_far_deviation = (int16)((float)(MC_IMAGE_W / 2) - far_avg);
    g_curve_error = g_far_deviation - g_near_deviation;
    {
        float curve_hint = far_avg - near_avg;
        float weight = MC_FORWARD_WEIGHT_NEAR;
        float weighted;
        if(curve_hint < 0.0f) curve_hint = -curve_hint;
        weight += curve_hint * 2.0f / (float)MC_IMAGE_W;
        if(weight > 0.85f) weight = 0.85f;
        weighted = near_avg * weight + far_avg * (1.0f - weight);
        if(g_far_turn_active && !g_crossroad_target_valid)
        {
            weighted += (float)g_far_turn_hint;
        }
        g_visual_deviation = (int16)((float)(MC_IMAGE_W / 2) - weighted);
    }
}

static void mc_update_visual_stability(void)
{
    float confidence_sum = 0.0f;
    int16 confidence_count = 0;
    float filter_gain;
    int16 max_step;
    int16 delta;
    int16 abs_deviation;

    for(int16 row = 0; row < MC_IMAGE_H; row++)
    {
        if(g_row_confidence[row] >= 0.20f)
        {
            confidence_sum += g_row_confidence[row];
            confidence_count++;
        }
    }

    g_frame_confidence = (confidence_count > 0)
        ? confidence_sum / (float)confidence_count : 0.0f;
    g_control_line_valid = (g_line_valid && g_frame_confidence >= MC_CONF_USABLE) ? 1 : 0;
    if(!g_control_line_valid) return;

    if(g_frame_confidence >= MC_CONF_GOOD)
    {
        filter_gain = MC_DEV_FILTER_FAST;
        max_step = MC_DEV_STEP_GOOD;
    }
    else if(g_frame_confidence >= MC_CONF_SLOW_SPEED)
    {
        filter_gain = MC_DEV_FILTER_MEDIUM;
        max_step = MC_DEV_STEP_MEDIUM;
    }
    else
    {
        filter_gain = MC_DEV_FILTER_SLOW;
        max_step = MC_DEV_STEP_LOW;
    }

    delta = (int16)((float)(g_visual_deviation - g_filtered_deviation) * filter_gain);
    delta = clamp_i16(delta, -max_step, max_step);
    g_filtered_deviation += delta;

    abs_deviation = g_filtered_deviation;
    if(abs_deviation < 0) abs_deviation = -abs_deviation;
    if(abs_deviation <= MC_DEV_DEADBAND_IN)
    {
        g_deadband_active = 1;
    }
    else if(abs_deviation >= MC_DEV_DEADBAND_OUT)
    {
        g_deadband_active = 0;
    }

    g_deviation = g_deadband_active ? 0 : g_filtered_deviation;
}

static void mc_imu_read_and_fuse(void)
{
    if(!imu_init_ok) return;

    imu660ra_get_gyro();
    imu660ra_get_acc();

    imu660_data.acc_x = imu660ra_acc_transition(imu660ra_acc_x);
    imu660_data.acc_y = imu660ra_acc_transition(imu660ra_acc_y);
    imu660_data.acc_z = imu660ra_acc_transition(imu660ra_acc_z);
    imu660_data.gyro_x = imu660ra_gyro_transition(imu660ra_gyro_x);
    imu660_data.gyro_y = imu660ra_gyro_transition(imu660ra_gyro_y);
    imu660_data.gyro_z = imu660ra_gyro_transition(imu660ra_gyro_z);

    imu660_calculate(0.01f);

    g_roll = imu660_data.roll;
    g_pitch = imu660_data.pitch;
    g_yaw = imu660_data.yaw;
    g_gyro_z = imu660_data.gyro_z;
}

static void mc_steering_control(void)
{
    float steer_target;
    float steer_delta;
    float steer_step;
    int16 base_speed;
    float k_steer_current;
    int16 left, right;
    int16 abs_curve;
    uint8 no_line_default_drive;

    no_line_default_drive = (!g_control_line_valid
        && (!g_ever_had_valid_line || g_blind_frame_count >= MC_BLIND_MAX_FRAMES));

    base_speed = g_cruise_speed;

    if(g_pitch > MC_PITCH_THRESH_UP)
    {
        base_speed += MC_PITCH_COMP_UP;
    }
    else if(g_pitch < MC_PITCH_THRESH_DOWN)
    {
        base_speed -= MC_PITCH_COMP_DOWN;
    }

    if(!no_line_default_drive
       && (g_deviation > MC_DEV_THRESH || g_deviation < -MC_DEV_THRESH))
    {
        base_speed -= g_curve_slow;
    }
    if(!no_line_default_drive
       && (g_curve_error > MC_CURVE_ERROR_THRESH || g_curve_error < -MC_CURVE_ERROR_THRESH))
    {
        base_speed -= MC_CURVE_SPEED_DROP;
    }
    if(!no_line_default_drive && g_crossroad_active)
    {
        base_speed -= MC_CROSSROAD_SPEED_DROP;
    }
    if(!g_control_line_valid || g_frame_confidence < MC_CONF_SLOW_SPEED)
    {
        base_speed -= MC_UNCERTAIN_SPEED_DROP;
    }
    base_speed = clamp_i16(base_speed, 0, 100);

    if(base_speed > g_speed_command)
    {
        g_speed_command += MC_SPEED_ACCEL_STEP;
        if(g_speed_command > base_speed) g_speed_command = base_speed;
    }
    else if(base_speed < g_speed_command)
    {
        g_speed_command -= MC_SPEED_DECEL_STEP;
        if(g_speed_command < base_speed) g_speed_command = base_speed;
    }
    base_speed = g_speed_command;

    k_steer_current = g_k_steer;
    abs_curve = no_line_default_drive ? 0
        : ((g_curve_error > 0) ? g_curve_error : -g_curve_error);
    if(g_control_line_valid)
    {
        float abs_gyro = (g_gyro_z > 0.0f) ? g_gyro_z : -g_gyro_z;
        int16 abs_dev = (g_deviation > 0) ? g_deviation : -g_deviation;
        if(abs_gyro < MC_GYRO_TURNING_THRESH && abs_dev < MC_EXIT_DEV_THRESH
           && abs_curve < MC_CURVE_ERROR_THRESH)
        {
            k_steer_current *= 0.5f;
        }
    }

    if(no_line_default_drive)
    {
        steer_target = 0.0f;
    }
    else
    {
        steer_target = k_steer_current * (float)g_deviation
            + MC_K_CURVE_FEEDFORWARD * (float)g_curve_error
            - MC_K_DAMP * g_gyro_z;
    }
    steer_step = (g_frame_confidence >= MC_CONF_GOOD)
        ? MC_STEER_STEP_GOOD : MC_STEER_STEP_LOW;
    steer_delta = steer_target - g_steer_command;
    if(steer_delta > steer_step) steer_delta = steer_step;
    if(steer_delta < -steer_step) steer_delta = -steer_step;
    g_steer_command += steer_delta;

    left = (int16)((float)base_speed - g_steer_command);
    right = (int16)((float)base_speed + g_steer_command);

    left = clamp_i16(left, -100, 100);
    right = clamp_i16(right, -100, 100);

    mc_motor_execute(left, right);
}

static void mc_motor_execute(int16 left, int16 right)
{
    g_motor_left = left;
    g_motor_right = right;
    motor_set_speed(MOTOR_1, left);
    motor_set_speed(MOTOR_2, right);
}

static int16 clamp_i16(int16 val, int16 min, int16 max)
{
    if(val < min) return min;
    if(val > max) return max;
    return val;
}

void MotionControl_ApplyParams(void)
{
    g_cruise_speed = g_mc_cruise_speed;
    g_k_steer = g_mc_k_steer;
    g_curve_slow = g_mc_curve_slow;
}

void MotionControl_SetCruiseSpeed(int16 speed)
{
    if(speed < 0) speed = 0;
    if(speed > 100) speed = 100;
    g_mc_cruise_speed = speed;
    g_cruise_speed = speed;
}

void MotionControl_SetKSteer(float k)
{
    if(k < 0.01f) k = 0.01f;
    if(k > 2.0f) k = 2.0f;
    g_mc_k_steer = k;
    g_k_steer = k;
}

void MotionControl_SetCurveSlow(int16 slow)
{
    if(slow < 0) slow = 0;
    if(slow > 40) slow = 40;
    g_mc_curve_slow = slow;
    g_curve_slow = slow;
}

int16 MotionControl_GetCruiseSpeed(void) { return g_mc_cruise_speed; }
float MotionControl_GetKSteer(void) { return g_mc_k_steer; }
int16 MotionControl_GetCurveSlow(void) { return g_mc_curve_slow; }




