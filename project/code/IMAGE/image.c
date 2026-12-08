#include "image.h"
#include "center.h"

#include <math.h>
#include <string.h>

#define IPS200_TYPE_SELECT    (IPS200_TYPE_SPI)
/* 双视图用竖屏 240x320：上灰度图、下鸟瞰图 */
#define IPS200_DISPLAY_DIR    (IPS200_PORTAIT_180)//翻转180°
/* 每处理这么多帧才刷一次屏，整帧刷屏约十几毫秒，逐帧刷会拖慢主循环 */
#define IMAGE_SHOW_DIV        (5)
/* 0 显示灰度图，非 0 按该阈值显示二值图 */
#define IMAGE_SHOW_THRESHOLD  (0)
/* 叠加层开关：灰度图叠加、鸟瞰画布、原始爬线点、平滑重采样线 */
#define IMAGE_SHOW_OVERLAY    (1)
#define IMAGE_SHOW_BIRD       (1)
#define IMAGE_SHOW_RAW        (1)
#define IMAGE_SHOW_FILT       (1)

/* 灰度图在屏幕上的左上角，188 宽居中于 240 */
#define IMAGE_ORIGIN_X        (26)
#define IMAGE_ORIGIN_Y        (0)
/* 文字区三行，紧贴灰度图下方 */
#define IMAGE_TEXT_X          (0)
#define IMAGE_TEXT_Y          (124)

/* 鸟瞰画布：屏幕下方 240x148，每像素 IMAGE_BIRD_SCALE 厘米，车固定在底部中央。
 * 1.0 时画布横向覆盖 +-120cm、纵向覆盖车前 143cm，放不下更远的赛道。
 * 画布顶在 172 是给上面三行文字让位。 */
#define IMAGE_BIRD_X          (0)
#define IMAGE_BIRD_Y          (172)
#define IMAGE_BIRD_W          (240)
#define IMAGE_BIRD_H          (148)
#define IMAGE_BIRD_SCALE      (1.0f)
#define IMAGE_BIRD_CAR_X      (120)
#define IMAGE_BIRD_CAR_Y      (315)
/* 鸟瞰参考网格间距，厘米 */
#define IMAGE_BIRD_GRID_CM    (50.0f)

uint8_t gray_image[IMAGE_H][IMAGE_W] = {{0}};

int crop = 0;
int scan_half = 150;

int white_x = -1;
int white_y = -1;
int white_len = 0;

int left_start_x = -1;
int left_start_y = -1;
int right_start_x = -1;
int right_start_y = -1;
bool left_start_found = false;
bool right_start_found = false;

int left_line[IMG_PTS][2] = {{0}};
int right_line[IMG_PTS][2] = {{0}};
int left_num = 0;
int right_num = 0;

float left_bird[IMG_PTS][2];
float right_bird[IMG_PTS][2];
int left_bird_num = 0;
int right_bird_num = 0;
float left_filt[IMG_PTS][2];
float right_filt[IMG_PTS][2];
int left_filt_num = 0;
int right_filt_num = 0;
float sample_dist = 0.01f;  /* 重采样点间距，单位米 */
int pixel_per_meter = 100;  /* 鸟瞰图比例：1 像素 = 1 厘米 */

/* 标定：鸟瞰 (x, y) -> 188x120 相机 (x, y)。X、Y 单位 cm，Y 原点为镜头正下方地面点。
 * 标定点为 4 条横向胶带与左右边线内沿交点，内沿间距 45cm，Y = -100/-60/-35/-28。 */
static const double change_un_Mat[3][3] = {
    { 12.781988,  -9.962455,  92.530978},
    { -0.030951,   0.104093, 361.646130},
    { -0.000494,  -0.102891,   1.000000}
};

static float bird_mat[3][3]; /* 相机 (x, y) -> 鸟瞰 (x, y) */
static float raw_mat[3][3];  /* 鸟瞰 (x, y) -> 相机 (x, y) */
static float line_work[RIGHT_OUT_PTS][2];
static bool projection_ready;

enum
{
    scan_min_height = 17,
    min_row = 8,
    scan_start_y = 119,
    block = 5,
    clip_val = 8,
    dark_min = 45,
    min_pts = 5,
    seed_dark_count = 2,
    seed_search_attempts = 4,
    seed_row_step = 3,
    edge_scan_top = 40,     /* 边界列搜索的最远行 */
    edge_margin = 2,        /* 种子点离图像边界至少这么多像素才爬线 */
    sample_step = 10,
    base_min = 100,
    cmp_step = 3,
    contrast_mul = 10000,
    contrast_th = 1000,
    smooth_kernel = 7
};

static volatile uint8_t frame_ready = 0;
static uint32_t process_us = 0;
static uint32_t show_us = 0;
static bool gray_visible = true;
static uint32_t fps = 0;
static uint32_t frame_count = 0;
static uint32_t fps_start_cycle = 0;

#if IMAGE_SHOW_BIRD
static float prev_left[IMG_PTS][2];
static float prev_right[IMG_PTS][2];
static float prev_mid[IMG_PTS][2];
static int prev_left_num = 0;
static int prev_right_num = 0;
static int prev_mid_num = 0;
static float prev_car_x = 0.0f;
static float prev_car_y = 0.0f;
static bool prev_valid = false;
static uint16_t prev_aim_sx = 0;
static uint16_t prev_aim_sy = 0;
static bool prev_aim_valid = false;
#endif

static int min_int(int a, int b)
{
    return a < b ? a : b;
}

static int max_int(int a, int b)
{
    return a > b ? a : b;
}

static void scan_bounds(int *min_x, int *max_x)
{
    const int half = max_int(20, min_int(scan_half, IMAGE_W));
    *min_x = max_int(block / 2 + 2, IMAGE_W / 2 - half);
    *max_x = min_int(IMAGE_W - block / 2 - 2, IMAGE_W / 2 + half);
}

int image_get_effective_image_height(void)
{
    return IMAGE_H - max_int(0, min_int(crop, IMAGE_H - 1));
}

int image_get_scan_start_y(void)
{
    const int height = image_get_effective_image_height();
    return height < scan_min_height ? -1 : max_int(min_row, min_int(scan_start_y, height - 8));
}

int image_get_effective_bottom_row(void)
{
    return image_get_effective_image_height() - 1;
}

bool find_white(void)
{
    const int scan_row = image_get_scan_start_y();
    int min_x;
    int max_x;
    int sample_min_x;
    int sample_max_x;
    int best_x;
    int best_y;
    int best_len = 0;
    bool found = false;
    int x;

    white_x = white_y = -1;
    white_len = 0;
    if (scan_row < 0)
    {
        return false;
    }

    scan_bounds(&min_x, &max_x);
    sample_min_x = max_int(min_x, min_int(50, max_x));
    sample_max_x = max_int(sample_min_x, min_int(IMAGE_W - 50, max_x));
    best_x = IMAGE_W / 2;
    best_y = scan_row;

    for (x = sample_min_x; x <= sample_max_x; x += sample_step)
    {
        int top;
        int len;
        int y;

        if (gray_image[scan_row][x] <= base_min)
        {
            continue;
        }

        top = scan_row;
        for (y = scan_row; y >= min_row; --y)
        {
            const int near_value = gray_image[y][x];
            const int compare_value = gray_image[y - cmp_step][x];
            const int sum = near_value + compare_value;

            if (sum > 0 && near_value > compare_value &&
                (near_value - compare_value) * contrast_mul / sum > contrast_th)
            {
                top = (y == scan_row) ? y : y - 2;
                if (top < min_row)
                {
                    top = min_row;
                }
                break;
            }
        }

        len = scan_row - top;
        if (!found || len > best_len)
        {
            best_x = x;
            best_y = top;
            best_len = len;
            found = true;
        }
    }

    white_x = best_x;
    white_y = best_y;
    white_len = best_len;
    return best_x >= 0;
}

static int get_thres(int x, int y)
{
    const int half = block / 2;
    const int height = image_get_effective_image_height();
    int sum = 0;
    int dy;
    int dx;
    int value;

    if (x < half || x >= IMAGE_W - half || y < half || y >= height - half)
    {
        return dark_min;
    }

    for (dy = -half; dy <= half; ++dy)
    {
        for (dx = -half; dx <= half; ++dx)
        {
            sum += gray_image[y + dy][x + dx];
        }
    }
    value = sum / (block * block) - clip_val;
    return value < dark_min ? dark_min : value;
}

/* 种子判定故意不加 dark_min 下限 */
static int seed_thres(int x, int y)
{
    const int half = block / 2;
    const int bottom = image_get_effective_bottom_row();
    int sum = 0;
    int dy;
    int dx;

    for (dy = -half; dy <= half; ++dy)
    {
        const int row = max_int(0, min_int(y + dy, bottom));
        for (dx = -half; dx <= half; ++dx)
        {
            sum += gray_image[row][x + dx];
        }
    }
    return sum / (block * block) - clip_val;
}

int trace_line(bool left, int start_x, int start_y, int line[][2], bool far)
{
    const int height = image_get_effective_image_height();
    const int half = block / 2;
    const int front[4][2] = {{0, -1}, {1, 0}, {0, 1}, {-1, 0}};
    const int side_left[4][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};
    const int side_right[4][2] = {{1, -1}, {1, 1}, {-1, 1}, {-1, -1}};
    const int edge = left ? 1 : 0;
    int x = start_x;
    int y = start_y;
    int dir = 0;
    int turn = 0;
    int num = 0;

    (void)far;
    if (height < scan_min_height || line == NULL)
    {
        return 0;
    }

    /* 保留源码左右不对称的边界 */
    while (num < IMG_PTS && x > half && x < IMAGE_W - half - 1 + edge &&
           y > half + 1 && y < height - half - 1 + edge && turn < 4)
    {
        const int thres = get_thres(x, y);
        const int front_value = gray_image[y + front[dir][1]][x + front[dir][0]];
        const int side_dx = left ? side_left[dir][0] : side_right[dir][0];
        const int side_dy = left ? side_left[dir][1] : side_right[dir][1];
        const int side_value = gray_image[y + side_dy][x + side_dx];

        if (front_value < thres)
        {
            dir = left ? (dir + 1) % 4 : (dir + 3) % 4;
            ++turn;
        }
        else if (side_value < thres)
        {
            x += front[dir][0];
            y += front[dir][1];
            line[num][0] = x;
            line[num][1] = y;
            ++num;
            turn = 0;
        }
        else
        {
            x += side_dx;
            y += side_dy;
            dir = left ? (dir + 3) % 4 : (dir + 1) % 4;
            line[num][0] = x;
            line[num][1] = y;
            ++num;
            turn = 0;
        }

        if (num >= 20 && num % 20 == 0)
        {
            const int dx = line[num - 1][0] - line[num - 20][0];
            const int dy = line[num - 1][1] - line[num - 20][1];
            if (dx * dx + dy * dy < 25)
            {
                break;
            }
        }
    }
    return num;
}

static void record_start(bool left, int x, int y)
{
    if (left)
    {
        left_start_x = x;
        left_start_y = y;
        left_start_found = true;
    }
    else
    {
        right_start_x = x;
        right_start_y = y;
        right_start_found = true;
    }
}

static int scan_seed_row(bool left, int start_x, int y, int limit, int line[][2])
{
    const int step = left ? -1 : 1;
    for (int x = start_x; left ? x >= limit + seed_dark_count : x <= limit - seed_dark_count; x += step)
    {
        int dark_num = 0;
        int i;
        for (i = 1; i <= seed_dark_count; ++i)
        {
            const int check_x = x + step * i;
            if (gray_image[y][check_x] < seed_thres(check_x, y))
            {
                ++dark_num;
            }
            else
            {
                break;
            }
        }
        if (dark_num >= seed_dark_count)
        {
            const int num = trace_line(left, x, y, line, false);
            if (num >= min_pts)
            {
                record_start(left, x, y);
                return num;
            }
        }
    }
    return 0;
}

/* 近处赛道宽度占满画面时边线在图像外，横向搜索必然失败。
 * 沿边界列从近到远等边线重新进入画面，再往上找到离边界够远的点做种子，
 * 近处缺失的那段边线不外推补齐。 */
static int scan_edge_column(bool left, int bound_x, int line[][2])
{
    const int inward = left ? 1 : -1;
    const int bottom = image_get_effective_bottom_row();
    const int top = max_int(min_row, edge_scan_top);
    int entry_y = -1;
    int y;

    /* 边界列在近处应是白（赛道内），往上才变暗（赛道外）；开头就是暗说明边线在图内 */
    if (gray_image[bottom][bound_x] < seed_thres(bound_x, bottom))
    {
        return 0;
    }

    for (y = bottom; y > top; --y)
    {
        if (gray_image[y - 1][bound_x] < seed_thres(bound_x, y - 1))
        {
            entry_y = y - 1;
            break;
        }
    }
    if (entry_y < 0)
    {
        return 0;
    }

    for (y = entry_y; y > top; --y)
    {
        int k;
        for (k = seed_dark_count; k <= edge_margin * 2; ++k)
        {
            const int x = bound_x + inward * k;
            int dark_num = 0;
            int i;

            if (gray_image[y][x] < seed_thres(x, y))
            {
                continue;
            }
            for (i = 1; i <= seed_dark_count; ++i)
            {
                const int check_x = x - inward * i;
                if (gray_image[y][check_x] < seed_thres(check_x, y))
                {
                    ++dark_num;
                }
                else
                {
                    break;
                }
            }
            if (dark_num < seed_dark_count)
            {
                continue;
            }

            /* 这行的边线就在 x；离边界够远才爬，否则贴着边缘爬不动 */
            if (k >= edge_margin)
            {
                const int num = trace_line(left, x, y, line, false);
                if (num >= min_pts)
                {
                    record_start(left, x, y);
                    return num;
                }
            }
            break;
        }
    }
    return 0;
}

static int scan_side(bool left, int min_x, int max_x, int scan_row)
{
    const int limit = left ? min_x : max_x;
    int (*line)[2] = left ? left_line : right_line;
    const int start_x = max_int(min_x, min_int(white_x, max_x));
    for (int attempt = 0; attempt < seed_search_attempts; ++attempt)
    {
        const int y = scan_row - attempt * seed_row_step;
        const int num = scan_seed_row(left, start_x, y, limit, line);
        if (num > 0)
        {
            return num;
        }
    }

    return scan_edge_column(left, limit, line);
}

void scan_lines(void)
{
    const int scan_row = image_get_scan_start_y();
    int min_x;
    int max_x;

    left_num = 0;
    right_num = 0;
    left_start_x = left_start_y = -1;
    right_start_x = right_start_y = -1;
    left_start_found = false;
    right_start_found = false;

    if (scan_row < 0 || white_x < 0)
    {
        return;
    }

    scan_bounds(&min_x, &max_x);
    left_num = scan_side(true, min_x, max_x, scan_row);
    right_num = scan_side(false, min_x, max_x, scan_row);
}

bool image_line_lost(void)
{
    return left_num < min_pts && right_num < min_pts;
}

/* 与源码一致：先按最大元素缩放，再用列主元的高斯消元求逆 */
static bool invert_matrix(const double src[3][3], double dst[3][3])
{
    double scale = 0.0;
    double a[3][6] = {{0.0}};
    for (int i = 0; i < 3; ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            if (!isfinite(src[i][j]))
            {
                return false;
            }
            const double magnitude = fabs(src[i][j]);
            if (magnitude > scale)
            {
                scale = magnitude;
            }
        }
    }
    if (scale == 0.0)
    {
        return false;
    }

    for (int i = 0; i < 3; ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            a[i][j] = src[i][j] / scale;
        }
        a[i][i + 3] = 1.0;
    }

    for (int col = 0; col < 3; ++col)
    {
        int pivot = col;
        for (int row = col + 1; row < 3; ++row)
        {
            if (fabs(a[row][col]) > fabs(a[pivot][col]))
            {
                pivot = row;
            }
        }
        if (fabs(a[pivot][col]) < 1e-12)
        {
            return false;
        }
        for (int j = 0; j < 6; ++j)
        {
            const double saved = a[col][j];
            a[col][j] = a[pivot][j];
            a[pivot][j] = saved;
        }
        const double divisor = a[col][col];
        for (int j = 0; j < 6; ++j)
        {
            a[col][j] /= divisor;
        }
        for (int row = 0; row < 3; ++row)
        {
            if (row == col)
            {
                continue;
            }
            const double factor = a[row][col];
            for (int j = 0; j < 6; ++j)
            {
                a[row][j] -= factor * a[col][j];
            }
        }
    }

    for (int i = 0; i < 3; ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            dst[i][j] = a[i][j + 3] / scale;
        }
    }
    return true;
}

static bool normalize_matrix(const double src[3][3], float dst[3][3])
{
    double scale = 0.0;
    for (int i = 0; i < 3; ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            if (!isfinite(src[i][j]))
            {
                return false;
            }
            const double magnitude = fabs(src[i][j]);
            if (magnitude > scale)
            {
                scale = magnitude;
            }
        }
    }
    if (scale == 0.0)
    {
        return false;
    }

    const double divisor = fabs(src[2][2]) > scale * 1e-12 ? src[2][2] : scale;
    for (int i = 0; i < 3; ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            dst[i][j] = (float)(src[i][j] / divisor);
            if (!isfinite(dst[i][j]))
            {
                return false;
            }
        }
    }
    return true;
}

bool image_projection_init(void)
{
    if (!projection_ready)
    {
        double forward[3][3];
        projection_ready = invert_matrix(change_un_Mat, forward) &&
                           normalize_matrix((const double (*)[3])forward, bird_mat) &&
                           normalize_matrix(change_un_Mat, raw_mat);
    }
    return projection_ready;
}

const float (*image_get_raw_projection(void))[3]
{
    return projection_ready ? (const float (*)[3])raw_mat : NULL;
}

static bool project_point(float matrix[3][3], float x, float y, float *px, float *py)
{
    if (!projection_ready || px == NULL || py == NULL || !isfinite(x) || !isfinite(y))
    {
        return false;
    }
    const float den = matrix[2][0] * x + matrix[2][1] * y + matrix[2][2];
    if (!isfinite(den) || fabsf(den) < 1e-4f)
    {
        return false;
    }
    const float tx = (matrix[0][0] * x + matrix[0][1] * y + matrix[0][2]) / den;
    const float ty = (matrix[1][0] * x + matrix[1][1] * y + matrix[1][2]) / den;
    if (!isfinite(tx) || !isfinite(ty))
    {
        return false;
    }
    *px = tx;
    *py = ty;
    return true;
}

bool image_to_bird(float x, float y, float *bird_x, float *bird_y)
{
    return project_point(bird_mat, x, y, bird_x, bird_y);
}

bool image_to_raw(float x, float y, float *raw_x, float *raw_y)
{
    return project_point(raw_mat, x, y, raw_x, raw_y);
}

static int map_line(int src[][2], int num, float dst[][2])
{
    if (!projection_ready)
    {
        return 0;
    }

    const int count = min_int(num, IMG_PTS);
    int out = 0;
    for (int i = 0; i < count; ++i)
    {
        const float x = (float)src[i][0];
        const float y = (float)src[i][1];
        if (image_to_bird(x, y, &dst[out][0], &dst[out][1]))
        {
            ++out;
        }
    }
    return out;
}

static void smooth_line(float src[][2], int num, float dst[][2])
{
    const int half = smooth_kernel / 2;
    const float weight_sum = (float)((half + 1) * (half + 1));
    for (int i = 0; i < num; ++i)
    {
        float x = 0.0f;
        float y = 0.0f;
        for (int j = -half; j <= half; ++j)
        {
            const int index = max_int(0, min_int(i + j, num - 1));
            const float weight = (float)(half + 1 - (j < 0 ? -j : j));
            x += src[index][0] * weight;
            y += src[index][1] * weight;
        }
        dst[i][0] = x / weight_sum;
        dst[i][1] = y / weight_sum;
    }
}

static int sample_line(float src[][2], int num, float dst[][2], int limit)
{
    const float step = sample_dist * (float)pixel_per_meter;
    if (num <= 0 || step <= 0.0f || !isfinite(step))
    {
        return 0;
    }

    dst[0][0] = src[0][0];
    dst[0][1] = src[0][1];
    int out = 1;
    float passed = 0.0f;
    float next = step;

    for (int i = 0; i < num - 1 && out < limit; ++i)
    {
        const float x0 = src[i][0];
        const float y0 = src[i][1];
        const float dx = src[i + 1][0] - x0;
        const float dy = src[i + 1][1] - y0;
        const float length = sqrtf(dx * dx + dy * dy);
        if (length < 1e-4f)
        {
            continue;
        }
        while (passed + length >= next && out < limit)
        {
            const float t = (next - passed) / length;
            dst[out][0] = x0 + dx * t;
            dst[out][1] = y0 + dy * t;
            ++out;
            next += step;
        }
        passed += length;
    }
    return out;
}

int image_resample_line_limit(float points[][2], int count, int limit)
{
    const int capacity = min_int(limit, RIGHT_OUT_PTS);
    const int num = sample_line(points, min_int(count, capacity), line_work, capacity);
    memcpy(points, line_work, (size_t)num * sizeof(points[0]));
    return num;
}

int image_resample_line_in_place(float points[][2], int count)
{
    return image_resample_line_limit(points, count, IMG_PTS);
}

void to_bird(void)
{
    left_bird_num = map_line(left_line, left_num, left_bird);
    right_bird_num = map_line(right_line, right_num, right_bird);
}

void filter_lines(void)
{
    const int left_count = min_int(left_bird_num, IMG_PTS);
    const int right_count = min_int(right_bird_num, IMG_PTS);

    smooth_line(left_bird, left_count, line_work);
    left_filt_num = sample_line(line_work, left_count, left_filt, IMG_PTS);
    smooth_line(right_bird, right_count, line_work);
    right_filt_num = sample_line(line_work, right_count, right_filt, IMG_PTS);
}

static uint32_t cycles_to_us(uint32_t cycles)
{
    return cycles / (SystemCoreClock / 1000000u);
}

static void update_fps(void)
{
    const uint32_t now = DWT->CYCCNT;
    const uint32_t elapsed = now - fps_start_cycle;

    if (elapsed >= SystemCoreClock)
    {
        fps = (uint32_t)((uint64_t)frame_count * (uint64_t)SystemCoreClock / (uint64_t)elapsed);
        frame_count = 0;
        fps_start_cycle = now;
    }
}

#if IMAGE_SHOW_BIRD
/* 鸟瞰坐标 -> 屏幕坐标，车固定在画布底部中央，前方朝上 */
static bool bird_to_screen(float bird_x, float bird_y, float origin_x, float origin_y,
                           uint16_t *sx, uint16_t *sy)
{
    const float x = (float)IMAGE_BIRD_CAR_X + (bird_x - origin_x) / IMAGE_BIRD_SCALE;
    const float y = (float)IMAGE_BIRD_CAR_Y - (origin_y - bird_y) / IMAGE_BIRD_SCALE;

    if (x < (float)IMAGE_BIRD_X || x >= (float)(IMAGE_BIRD_X + IMAGE_BIRD_W) ||
        y < (float)IMAGE_BIRD_Y || y >= (float)(IMAGE_BIRD_Y + IMAGE_BIRD_H))
    {
        return false;
    }
    *sx = (uint16_t)x;
    *sy = (uint16_t)y;
    return true;
}

static void draw_bird_line(float pts[][2], int num, float origin_x, float origin_y,
                           uint16_t color)
{
    bool linked = false;
    uint16_t last_x = 0;
    uint16_t last_y = 0;

    for (int i = 0; i < num; ++i)
    {
        uint16_t sx;
        uint16_t sy;
        if (!bird_to_screen(pts[i][0], pts[i][1], origin_x, origin_y, &sx, &sy))
        {
            linked = false;
            continue;
        }
        if (linked)
        {
            ips200_draw_line(last_x, last_y, sx, sy, color);
        }
        else
        {
            ips200_draw_point(sx, sy, color);
        }
        last_x = sx;
        last_y = sy;
        linked = true;
    }
}

/* 参考网格与车位置标记，位置固定，擦除后要重画 */
static void draw_bird_static(void)
{
    const int step = (int)(IMAGE_BIRD_GRID_CM / IMAGE_BIRD_SCALE + 0.5f);

    for (int y = IMAGE_BIRD_CAR_Y - step; y >= IMAGE_BIRD_Y; y -= step)
    {
        ips200_draw_line(IMAGE_BIRD_X, (uint16_t)y,
                         IMAGE_BIRD_X + IMAGE_BIRD_W - 1, (uint16_t)y, RGB565_GRAY);
    }
    ips200_draw_line(IMAGE_BIRD_CAR_X, IMAGE_BIRD_Y,
                     IMAGE_BIRD_CAR_X, IMAGE_BIRD_Y + IMAGE_BIRD_H - 1, RGB565_GRAY);

    for (int dy = 0; dy < 3; ++dy)
    {
        ips200_draw_line(IMAGE_BIRD_CAR_X - 3, (uint16_t)(IMAGE_BIRD_CAR_Y + dy),
                         IMAGE_BIRD_CAR_X + 3, (uint16_t)(IMAGE_BIRD_CAR_Y + dy), RGB565_YELLOW);
    }
}

/* 预瞄点：5x5 方块 */
static void draw_aim_block(uint16_t sx, uint16_t sy, uint16_t color)
{
    for (int dy = -2; dy <= 2; ++dy)
    {
        const int y = (int)sy + dy;
        if (y < IMAGE_BIRD_Y || y >= IMAGE_BIRD_Y + IMAGE_BIRD_H)
        {
            continue;
        }
        for (int dx = -2; dx <= 2; ++dx)
        {
            const int x = (int)sx + dx;
            if (x < IMAGE_BIRD_X || x >= IMAGE_BIRD_X + IMAGE_BIRD_W)
            {
                continue;
            }
            ips200_draw_point((uint16_t)x, (uint16_t)y, color);
        }
    }
}

static void draw_bird_view(void)
{
    float view_car_x = 0.0f;
    float view_car_y = 0.0f;
    const int mid_show = mid_num < IMG_PTS ? mid_num : IMG_PTS;

    if (prev_valid)
    {
        draw_bird_line(prev_left, prev_left_num, prev_car_x, prev_car_y, RGB565_BLACK);
        draw_bird_line(prev_right, prev_right_num, prev_car_x, prev_car_y, RGB565_BLACK);
        draw_bird_line(prev_mid, prev_mid_num, prev_car_x, prev_car_y, RGB565_BLACK);
    }
    if (prev_aim_valid)
    {
        draw_aim_block(prev_aim_sx, prev_aim_sy, RGB565_BLACK);
    }
    draw_bird_static();

    if (!projection_ready ||
        !image_to_bird(IMAGE_W / 2.0f, (float)image_get_effective_bottom_row(),
                       &view_car_x, &view_car_y))
    {
        prev_valid = false;
        prev_aim_valid = false;
        ips200_show_string(IMAGE_BIRD_X + 4, IMAGE_BIRD_Y + 4, "PROJ FAIL");
        return;
    }

    draw_bird_line(left_filt, left_filt_num, view_car_x, view_car_y, RGB565_MAGENTA);
    draw_bird_line(right_filt, right_filt_num, view_car_x, view_car_y, RGB565_GREEN);
    draw_bird_line(mid, mid_show, view_car_x, view_car_y, RGB565_WHITE);

    prev_aim_valid = false;
    if (aim_ok && bird_to_screen(aim_x, aim_y, view_car_x, view_car_y,
                                 &prev_aim_sx, &prev_aim_sy))
    {
        draw_aim_block(prev_aim_sx, prev_aim_sy, RGB565_RED);
        prev_aim_valid = true;
    }

    memcpy(prev_left, left_filt, (size_t)left_filt_num * sizeof(prev_left[0]));
    memcpy(prev_right, right_filt, (size_t)right_filt_num * sizeof(prev_right[0]));
    memcpy(prev_mid, mid, (size_t)mid_show * sizeof(prev_mid[0]));
    prev_left_num = left_filt_num;
    prev_right_num = right_filt_num;
    prev_mid_num = mid_show;
    prev_car_x = view_car_x;
    prev_car_y = view_car_y;
    prev_valid = true;
}
#endif

void image_clock_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xc5acce55u;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void image_init(void)
{
    image_clock_init();
    image_projection_init();

    ips200_set_dir(IPS200_DISPLAY_DIR);    /* 必须先于 init，MADCTL 在 init 内按当前方向写入 */
    ips200_init(IPS200_TYPE_SELECT);
    ips200_set_font(IPS200_8X16_FONT);
    ips200_set_color(RGB565_WHITE, RGB565_BLACK);
    ips200_clear();

    ips200_show_string(0, 0, "mt9v03x init.");
    while (mt9v03x_init())
    {
        ips200_show_string(0, 16, "mt9v03x reinit.");
        system_delay_ms(500);
    }
    ips200_show_string(0, 16, "init success.");
    system_delay_ms(200);
    ips200_clear();

#if IMAGE_SHOW_BIRD
    draw_bird_static();
#endif

    fps_start_cycle = DWT->CYCCNT;
}

void image_capture(const uint8_t *image)
{
    if (!frame_ready)
    {
        memcpy(gray_image, image, sizeof(gray_image));
        frame_ready = 1;
    }
}

bool image_process(void)
{
    if (!frame_ready)
    {
        return false;
    }

    const uint32_t start = DWT->CYCCNT;

    find_white();
    scan_lines();
    to_bird();
    filter_lines();

    process_us = cycles_to_us(DWT->CYCCNT - start);
    frame_ready = 0;
    ++frame_count;
    update_fps();
    return true;
}

#if IMAGE_SHOW_OVERLAY
static void draw_image_point(int x, int y, uint16_t color)
{
    ips200_draw_point((uint16_t)(IMAGE_ORIGIN_X + max_int(0, min_int(x, IMAGE_W - 1))),
                      (uint16_t)(IMAGE_ORIGIN_Y + max_int(0, min_int(y, IMAGE_H - 1))), color);
}

static void draw_seed(int x, int y, uint16_t color)
{
    for (int dy = -1; dy <= 1; ++dy)
    {
        for (int dx = -1; dx <= 1; ++dx)
        {
            draw_image_point(x + dx, y + dy, color);
        }
    }
}

static void draw_filt(float pts[][2], int num, uint16_t color)
{
    for (int i = 0; i < num; ++i)
    {
        float raw_x;
        float raw_y;
        if (image_to_raw(pts[i][0], pts[i][1], &raw_x, &raw_y) &&
            raw_x >= 0.0f && raw_x < (float)IMAGE_W && raw_y >= 0.0f && raw_y < (float)IMAGE_H)
        {
            draw_image_point((int)raw_x, (int)raw_y, color);
        }
    }
}

static void draw_overlay(void)
{
    const int scan_row = image_get_scan_start_y();

    if (scan_row >= 0)
    {
        ips200_draw_line(IMAGE_ORIGIN_X, (uint16_t)(IMAGE_ORIGIN_Y + scan_row),
                         IMAGE_ORIGIN_X + 9, (uint16_t)(IMAGE_ORIGIN_Y + scan_row), RGB565_CYAN);
        ips200_draw_line(IMAGE_ORIGIN_X + IMAGE_W - 10, (uint16_t)(IMAGE_ORIGIN_Y + scan_row),
                         IMAGE_ORIGIN_X + IMAGE_W - 1, (uint16_t)(IMAGE_ORIGIN_Y + scan_row), RGB565_CYAN);
    }

    if (white_x >= 0 && white_y >= 0 && scan_row >= white_y)
    {
        ips200_draw_line((uint16_t)(IMAGE_ORIGIN_X + white_x), (uint16_t)(IMAGE_ORIGIN_Y + white_y),
                         (uint16_t)(IMAGE_ORIGIN_X + white_x), (uint16_t)(IMAGE_ORIGIN_Y + scan_row),
                         RGB565_BROWN);
    }

#if IMAGE_SHOW_RAW
    for (int i = 0; i < left_num; ++i)
    {
        draw_image_point(left_line[i][0], left_line[i][1], RGB565_RED);
    }
    for (int i = 0; i < right_num; ++i)
    {
        draw_image_point(right_line[i][0], right_line[i][1], RGB565_BLUE);
    }
#endif

#if IMAGE_SHOW_FILT
    draw_filt(left_filt, left_filt_num, RGB565_MAGENTA);
    draw_filt(right_filt, right_filt_num, RGB565_GREEN);
#endif

    if (left_start_found)
    {
        draw_seed(left_start_x, left_start_y, RGB565_YELLOW);
    }
    if (right_start_found)
    {
        draw_seed(right_start_x, right_start_y, RGB565_YELLOW);
    }
}
#endif

void image_set_gray_visible(bool visible)
{
    gray_visible = visible;
}

bool image_gray_visible(void)
{
    return gray_visible;
}

void image_show(void)
{
    static uint32_t show_count = 0;
    static bool gray_was_visible = true;

    if (show_count++ % IMAGE_SHOW_DIV != 0)
    {
        return;
    }

    const uint32_t start = DWT->CYCCNT;
    if (gray_visible)
    {
        ips200_show_gray_image(IMAGE_ORIGIN_X, IMAGE_ORIGIN_Y, gray_image[0],
                               IMAGE_W, IMAGE_H, IMAGE_W, IMAGE_H, IMAGE_SHOW_THRESHOLD);
#if IMAGE_SHOW_OVERLAY
        draw_overlay();
#endif
    }
    else if (gray_was_visible)
    {
        /* 刚从显示切到隐藏，把屏幕上残留的灰度图清掉，文字区下面会重画 */
        ips200_clear();
    }
    gray_was_visible = gray_visible;
#if IMAGE_SHOW_BIRD
    draw_bird_view();
#endif
    show_us = cycles_to_us(DWT->CYCCNT - start);

    ips200_set_color(RGB565_WHITE, RGB565_BLACK);
    ips200_show_string(IMAGE_TEXT_X, IMAGE_TEXT_Y, "fps:");
    ips200_show_uint(IMAGE_TEXT_X + 32, IMAGE_TEXT_Y, fps, 4);
    ips200_show_string(IMAGE_TEXT_X + 72, IMAGE_TEXT_Y, "L:");
    ips200_show_uint(IMAGE_TEXT_X + 88, IMAGE_TEXT_Y, (uint32_t)left_num, 3);
    ips200_show_string(IMAGE_TEXT_X + 120, IMAGE_TEXT_Y, "R:");
    ips200_show_uint(IMAGE_TEXT_X + 136, IMAGE_TEXT_Y, (uint32_t)right_num, 3);
    ips200_show_string(IMAGE_TEXT_X + 168, IMAGE_TEXT_Y, "lost:");
    ips200_show_uint(IMAGE_TEXT_X + 208, IMAGE_TEXT_Y, image_line_lost() ? 1 : 0, 1);

    ips200_show_string(IMAGE_TEXT_X, IMAGE_TEXT_Y + 16, "p us:");
    ips200_show_uint(IMAGE_TEXT_X + 40, IMAGE_TEXT_Y + 16, process_us, 6);
}

uint32_t image_get_process_us(void)
{
    return process_us;
}

uint32_t image_get_show_us(void)
{
    return show_us;
}

uint32_t image_get_fps(void)
{
    return fps;
}
