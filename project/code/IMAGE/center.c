#include "center.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

float mid[RIGHT_OUT_PTS][2];
int mid_num;

float road_width = 0.45f;
/* 预瞄点沿中线离视野最底端的距离。视野底端在后轴前方 38.5cm，所以后轴到预瞄点
 * 是 38.5cm + 这个值。纯跟踪的最小转弯半径正好等于这个纵向距离，赛道最小弯道 */
float aim_distance = 0.10f;

float err, guide;
int aim_id = -1;
float aim_x, aim_y;
float car_x, car_y;
bool aim_ok;

enum
{
    MIN_SHIFT_POINTS = 3,
    AUTO_MIN_POINTS = 11,
    RAW_COUNT_GAP = 70
};

static inline int clip(int value, int low, int high)
{
    return value < low ? low : (value > high ? high : value);
}

static int trim_prefix(int count, int first)
{
    const int remaining = count - first;
    memmove(mid, mid + first, (size_t)remaining * sizeof(mid[0]));
    return remaining;
}

/* Align the shifted near end to the first Y of the original edge. */
static int align_near_end(int count, float ref_y, float scale)
{
    int best = 0;
    const float first_diff = fabsf(mid[0][1] - ref_y);
    float best_diff = first_diff;
    for (int i = 1; i < count; ++i)
    {
        const float diff = fabsf(mid[i][1] - ref_y);
        if (diff < best_diff)
        {
            best = i;
            best_diff = diff;
        }
    }
    if (best > 0 && first_diff - best_diff >= scale && count - best >= MIN_SHIFT_POINTS)
    {
        return trim_prefix(count, best);
    }
    return count;
}

static int remove_y_reversals(int count, float tolerance)
{
    int write = 1;
    for (int read = 1; read < count; ++read)
    {
        if (mid[read][1] <= mid[write - 1][1] + tolerance)
        {
            mid[write][0] = mid[read][0];
            mid[write][1] = mid[read][1];
            ++write;
        }
    }
    return write;
}

/* One [1, 2, 1] smoothing pass, preserving the two endpoints. */
static void smooth_shifted_line(int count)
{
    float prev_x = mid[0][0];
    float prev_y = mid[0][1];
    for (int i = 1; i < count - 1; ++i)
    {
        const float x = mid[i][0];
        const float y = mid[i][1];
        mid[i][0] = (prev_x + x * 2.0f + mid[i + 1][0]) * 0.25f;
        mid[i][1] = (prev_y + y * 2.0f + mid[i + 1][1]) * 0.25f;
        prev_x = x;
        prev_y = y;
    }
}

/* The near-to-far tangent gives the inward normal on the left edge.
 * A negative distance reverses it for the right edge.
 */
static void shift_edge(float edge[][2], int count, float distance)
{
    /* The original tangent used 5 samples at 2 cm spacing on each side. */
    const int step = (int)fminf(0.10f / sample_dist + 0.5f, (float)IMG_PTS);
    for (int i = 0; i < count; ++i)
    {
        int span = i < step ? i : step;
        if (count - 1 - i < span)
        {
            span = count - 1 - i;
        }
        int prev = i - span;
        int next = i + span;
        if (prev == next)
        {
            prev = i > 0 ? i - 1 : 0;
            next = i < count - 1 ? i + 1 : count - 1;
        }

        float nx = edge[prev][1] - edge[next][1];
        float ny = edge[next][0] - edge[prev][0];
        const float length = sqrtf(nx * nx + ny * ny);
        if (length > 1e-3f)
        {
            nx /= length;
            ny /= length;
        }
        else
        {
            nx = 1.0f;
            ny = 0.0f;
        }
        mid[i][0] = edge[i][0] + nx * distance;
        mid[i][1] = edge[i][1] + ny * distance;
    }
}

void generate_center_line(void)
{
    mid_num = 0;
    if (sample_dist <= 0.0f || !isfinite(sample_dist))
    {
        return;
    }

    const int raw_gap = left_num - right_num;
    int side = 0;
    if (left_filt_num >= AUTO_MIN_POINTS && raw_gap > RAW_COUNT_GAP)
    {
        side = 1;
    }
    else if (right_filt_num >= AUTO_MIN_POINTS && raw_gap < -RAW_COUNT_GAP)
    {
        side = 2;
    }

    /* Convert source bird's-eye tolerances from 55 px/m to the current scale. */
    const float scale = (float)pixel_per_meter / 55.0f;
    const float y_tolerance = 0.5f * scale;
    int count;
    if (side == 1 || side == 2)
    {
        const bool use_left = side == 1;
        float (*edge)[2] = use_left ? left_filt : right_filt;
        count = use_left ? left_filt_num : right_filt_num;
        if (count < MIN_SHIFT_POINTS)
        {
            return;
        }
        const float half_width = 0.5f * road_width * (float)pixel_per_meter;
        shift_edge(edge, count, use_left ? half_width : -half_width);
        count = align_near_end(count, edge[0][1], scale);
        count = remove_y_reversals(count, y_tolerance);
        if (count > 2)
        {
            smooth_shifted_line(count);
            count = remove_y_reversals(count, y_tolerance);
        }
    }
    else if (left_filt_num >= AUTO_MIN_POINTS && right_filt_num >= AUTO_MIN_POINTS &&
             abs(raw_gap) <= RAW_COUNT_GAP)
    {
        count = left_filt_num < right_filt_num ? left_filt_num : right_filt_num;
        for (int i = 0; i < count; ++i)
        {
            mid[i][0] = (left_filt[i][0] + right_filt[i][0]) * 0.5f;
            mid[i][1] = (left_filt[i][1] + right_filt[i][1]) * 0.5f;
        }
        count = remove_y_reversals(count, y_tolerance);
    }
    else
    {
        return;
    }

    if (count > 1)
    {
        mid_num = image_resample_line_limit(mid, count, IMG_PTS);
    }
}

enum
{
    PREVIEW_MIN_POINTS = 3,
    PREVIEW_HOLD_FRAMES = 8
};

static float last_err;
static int err_hold = PREVIEW_HOLD_FRAMES;

static int select_aim_point(int preferred_id, float scale)
{
    const float min_forward = 6.0f * scale;
    for (int i = preferred_id; i < mid_num; ++i)
    {
        if (car_y - mid[i][1] >= min_forward)
        {
            return i;
        }
    }
    for (int i = preferred_id - 1; i >= 0; --i)
    {
        if (car_y - mid[i][1] >= min_forward)
        {
            return i;
        }
    }

    int best = 0;
    float best_forward = car_y - mid[0][1];
    for (int i = 1; i < mid_num; ++i)
    {
        const float forward = car_y - mid[i][1];
        if (forward > best_forward)
        {
            best = i;
            best_forward = forward;
        }
    }
    if (best_forward >= 1.5f * scale)
    {
        return best;
    }
    return preferred_id;
}

static void hold_error(void)
{
    const float decay = 3.0f; /* Degrees per processed frame after the hold period. */
    if (err_hold < PREVIEW_HOLD_FRAMES)
    {
        ++err_hold;
    }
    else if (last_err > decay)
    {
        last_err -= decay;
    }
    else if (last_err < -decay)
    {
        last_err += decay;
    }
    else
    {
        last_err = 0.0f;
    }
    err = last_err;
    guide = (float)clip((int)err, -150, 150);
}

void calc_error(void)
{
    aim_ok = false;
    aim_id = -1;
    aim_x = aim_y = 0.0f;
    car_x = car_y = 0.0f;
    const float raw_bottom = (float)image_get_effective_bottom_row();
    if (!image_to_bird(IMAGE_W / 2.0f, raw_bottom, &car_x, &car_y) ||
        mid_num < PREVIEW_MIN_POINTS || mid_num > RIGHT_OUT_PTS ||
        pixel_per_meter <= 0 || sample_dist <= 0.0f ||
        !isfinite(sample_dist) || !isfinite(aim_distance))
    {
        hold_error();
        return;
    }

    const float preferred = roundf(aim_distance / sample_dist);
    int preferred_id = 0;
    if (preferred >= (float)(mid_num - 1))
    {
        preferred_id = mid_num - 1;
    }
    else if (preferred > 0.0f)
    {
        preferred_id = (int)preferred;
    }

    /* Pro's forward tolerances use 55 bird's-eye pixels per meter. */
    const float scale = (float)pixel_per_meter / 55.0f;
    const int id = select_aim_point(preferred_id, scale);
    const float dx = mid[id][0] - car_x;
    float dy = car_y - mid[id][1];
    if (!isfinite(dx) || !isfinite(dy))
    {
        hold_error();
        return;
    }
    if (dy < 0.01f * scale)
    {
        dy = 0.01f * scale;
    }

    aim_id = id;
    aim_x = mid[id][0];
    aim_y = mid[id][1];
    aim_ok = true;
    err = 0.0f;
    if (dx * dx + dy * dy > 0.001f * scale * scale)
    {
        err = atanf(dx / dy) * 180.0f / 3.1415926535f;
    }
    guide = (float)clip((int)err, -150, 150);
    last_err = err;
    err_hold = 0;
}

void center_update(void)
{
    generate_center_line();
    calc_error();
}
