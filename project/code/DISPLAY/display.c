#include "display.h"

#include "IMAGE/image.h"

#include <math.h>
#include <string.h>

/* 双视图用竖屏 240x320：上灰度图、下鸟瞰图。
 * Task 4 把 image.c 里的 IPS200_DISPLAY_DIR 一起删了，值必须和原来一样，
 * 否则整屏上下颠倒。 */
#define DISPLAY_DIR          (IPS200_PORTAIT_180)
/* 0 显示灰度图，非 0 按该阈值显示二值图 */
#define DISPLAY_THRESHOLD    (0)

/* 灰度图在屏幕上的左上角，188 宽居中于 240 */
#define DISPLAY_ORIGIN_X     (26)
#define DISPLAY_ORIGIN_Y     (0)
/* 文字区两行，紧贴灰度图下方 */
#define DISPLAY_TEXT_X       (0)
#define DISPLAY_TEXT_Y       (124)
/* 第三行：纯跟踪的中间量 */
#define DISPLAY_STEER_Y      (156)
/* 第二行 p us 后面的空位放电机状态，8 字符正好贴到屏幕右边界放灰度开关 */
#define DISPLAY_MOTOR_X      (96)
#define DISPLAY_MOTOR_Y      (140)
#define DISPLAY_GRAY_X       (176)

static int min_int(int a, int b)
{
    return a < b ? a : b;
}

static int max_int(int a, int b)
{
    return a > b ? a : b;
}

/* 单应变换，判据和 image.c 里的 project_point() 一一对应：
 * |den| < 1e-4 防除零出 Inf，isfinite 防 NaN 传播到屏幕坐标
 * （NaN 转 uint16_t 是未定义行为，会画出乱线）。 */
static bool project(const float m[3][3], bool ready, float x, float y, float *px, float *py)
{
    if (!ready || !isfinite(x) || !isfinite(y))
    {
        return false;
    }
    const float den = m[2][0] * x + m[2][1] * y + m[2][2];
    if (!isfinite(den) || fabsf(den) < 1e-4f)
    {
        return false;
    }
    const float tx = (m[0][0] * x + m[0][1] * y + m[0][2]) / den;
    const float ty = (m[1][0] * x + m[1][1] * y + m[1][2]) / den;
    if (!isfinite(tx) || !isfinite(ty))
    {
        return false;
    }
    *px = tx;
    *py = ty;
    return true;
}

/* 相机 → 鸟瞰 */
static bool frame_to_bird(const DisplayFrame *f, float x, float y,
                          float *bird_x, float *bird_y)
{
    return project(f->bird_mat, f->projection_ready != 0u, x, y, bird_x, bird_y);
}

/* 鸟瞰 → 相机，画滤波线回原始图像时用 */
static bool frame_to_raw(const DisplayFrame *f, float x, float y,
                         float *raw_x, float *raw_y)
{
    return project(f->raw_mat, f->projection_ready != 0u, x, y, raw_x, raw_y);
}

/* ---------- 灰度图上的叠加层 ---------- */

static void draw_image_point(int x, int y, uint16_t color)
{
    ips200_draw_point((uint16_t)(DISPLAY_ORIGIN_X + max_int(0, min_int(x, IMAGE_W - 1))),
                      (uint16_t)(DISPLAY_ORIGIN_Y + max_int(0, min_int(y, IMAGE_H - 1))), color);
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

static void draw_filt(const DisplayFrame *f, const float pts[][2], int num, uint16_t color)
{
    for (int i = 0; i < num; ++i)
    {
        float raw_x;
        float raw_y;
        if (frame_to_raw(f, pts[i][0], pts[i][1], &raw_x, &raw_y) &&
            raw_x >= 0.0f && raw_x < (float)IMAGE_W && raw_y >= 0.0f && raw_y < (float)IMAGE_H)
        {
            draw_image_point((int)raw_x, (int)raw_y, color);
        }
    }
}

static void draw_overlay(const DisplayFrame *f)
{
    const int scan_row = f->scan_start_y;

    if (scan_row >= 0)
    {
        ips200_draw_line(DISPLAY_ORIGIN_X, (uint16_t)(DISPLAY_ORIGIN_Y + scan_row),
                         DISPLAY_ORIGIN_X + 9, (uint16_t)(DISPLAY_ORIGIN_Y + scan_row), RGB565_CYAN);
        ips200_draw_line(DISPLAY_ORIGIN_X + IMAGE_W - 10, (uint16_t)(DISPLAY_ORIGIN_Y + scan_row),
                         DISPLAY_ORIGIN_X + IMAGE_W - 1, (uint16_t)(DISPLAY_ORIGIN_Y + scan_row), RGB565_CYAN);
    }

    if (f->white_x >= 0 && f->white_y >= 0 && scan_row >= f->white_y)
    {
        ips200_draw_line((uint16_t)(DISPLAY_ORIGIN_X + f->white_x), (uint16_t)(DISPLAY_ORIGIN_Y + f->white_y),
                         (uint16_t)(DISPLAY_ORIGIN_X + f->white_x), (uint16_t)(DISPLAY_ORIGIN_Y + scan_row),
                         RGB565_BROWN);
    }

    for (int i = 0; i < f->left_num; ++i)
    {
        draw_image_point(f->left_line[i][0], f->left_line[i][1], RGB565_RED);
    }
    for (int i = 0; i < f->right_num; ++i)
    {
        draw_image_point(f->right_line[i][0], f->right_line[i][1], RGB565_BLUE);
    }

    draw_filt(f, f->left_filt, f->left_filt_num, RGB565_MAGENTA);
    draw_filt(f, f->right_filt, f->right_filt_num, RGB565_GREEN);

    if (f->left_start_found)
    {
        draw_seed(f->left_start_x, f->left_start_y, RGB565_YELLOW);
    }
    if (f->right_start_found)
    {
        draw_seed(f->right_start_x, f->right_start_y, RGB565_YELLOW);
    }
}

/* ---------- 鸟瞰画布 ---------- */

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

static void draw_bird_line(const float pts[][2], int num, float origin_x, float origin_y,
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

/* 上一帧画过的内容，这一帧先用黑色擦掉再重画。
 * 这些是 CM7_1 本地的绘制状态，不进快照。 */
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

static void draw_bird_view(const DisplayFrame *f)
{
    float view_car_x = 0.0f;
    float view_car_y = 0.0f;
    const int mid_show = f->mid_num < IMG_PTS ? f->mid_num : IMG_PTS;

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

    if (!frame_to_bird(f, IMAGE_W / 2.0f, (float)f->effective_bottom_row,
                       &view_car_x, &view_car_y))
    {
        prev_valid = false;
        prev_aim_valid = false;
        ips200_show_string(IMAGE_BIRD_X + 4, IMAGE_BIRD_Y + 4, "PROJ FAIL");
        return;
    }

    draw_bird_line(f->left_filt, f->left_filt_num, view_car_x, view_car_y, RGB565_MAGENTA);
    draw_bird_line(f->right_filt, f->right_filt_num, view_car_x, view_car_y, RGB565_GREEN);
    draw_bird_line(f->mid, mid_show, view_car_x, view_car_y, RGB565_WHITE);

    prev_aim_valid = false;
    if (f->aim_ok && bird_to_screen(f->aim_x, f->aim_y, view_car_x, view_car_y,
                                    &prev_aim_sx, &prev_aim_sy))
    {
        draw_aim_block(prev_aim_sx, prev_aim_sy, RGB565_RED);
        prev_aim_valid = true;
    }

    memcpy(prev_left, f->left_filt, (size_t)f->left_filt_num * sizeof(prev_left[0]));
    memcpy(prev_right, f->right_filt, (size_t)f->right_filt_num * sizeof(prev_right[0]));
    memcpy(prev_mid, f->mid, (size_t)mid_show * sizeof(prev_mid[0]));
    prev_left_num = f->left_filt_num;
    prev_right_num = f->right_filt_num;
    prev_mid_num = mid_show;
    prev_car_x = view_car_x;
    prev_car_y = view_car_y;
    prev_valid = true;
}

/* ---------- 三个页面 ---------- */

static uint32_t render_count;
static bool gray_was_visible = true;
static float drawn_angle = -1.0f;

/* 页 0：灰度图爬线 + 鸟瞰图 + 三行文字。
 * 下面那行是纯跟踪的中间量：x 是预瞄点相对车身中轴线的横向偏移（右为正），
 * y 是预瞄点到后轴中心的纵向距离，d 是算出来的前轮转角，
 * s 是夹过限位的目标舵机角度。长度单位都是厘米，角度单位是度。 */
static void render_page_vision(const DisplayFrame *f)
{
    if (f->gray_visible)
    {
        ips200_show_gray_image(DISPLAY_ORIGIN_X, DISPLAY_ORIGIN_Y, f->gray[0],
                               IMAGE_W, IMAGE_H, IMAGE_W, IMAGE_H, DISPLAY_THRESHOLD);
        draw_overlay(f);
    }
    else if (gray_was_visible)
    {
        /* 刚从显示切到隐藏，把屏幕上残留的灰度图清掉，文字区下面会重画 */
        ips200_clear();
    }
    gray_was_visible = f->gray_visible != 0u;

    draw_bird_view(f);

    ips200_set_color(RGB565_WHITE, RGB565_BLACK);
    ips200_show_string(DISPLAY_TEXT_X, DISPLAY_TEXT_Y, "fps:");
    ips200_show_uint(DISPLAY_TEXT_X + 32, DISPLAY_TEXT_Y, f->fps, 4);
    ips200_show_string(DISPLAY_TEXT_X + 72, DISPLAY_TEXT_Y, "L:");
    ips200_show_uint(DISPLAY_TEXT_X + 88, DISPLAY_TEXT_Y, (uint32_t)f->left_num, 3);
    ips200_show_string(DISPLAY_TEXT_X + 120, DISPLAY_TEXT_Y, "R:");
    ips200_show_uint(DISPLAY_TEXT_X + 136, DISPLAY_TEXT_Y, (uint32_t)f->right_num, 3);
    ips200_show_string(DISPLAY_TEXT_X + 168, DISPLAY_TEXT_Y, "lost:");
    ips200_show_uint(DISPLAY_TEXT_X + 208, DISPLAY_TEXT_Y, f->line_lost ? 1u : 0u, 1);

    ips200_show_string(DISPLAY_TEXT_X, DISPLAY_TEXT_Y + 16, "p us:");
    ips200_show_uint(DISPLAY_TEXT_X + 40, DISPLAY_TEXT_Y + 16, f->process_us, 6);

    ips200_show_string(0, DISPLAY_STEER_Y, "x");
    ips200_show_float(8, DISPLAY_STEER_Y, (double)f->aim_x_cm, 3, 1);
    ips200_show_string(56, DISPLAY_STEER_Y, "y");
    ips200_show_float(64, DISPLAY_STEER_Y, (double)f->aim_y_cm, 3, 1);
    ips200_show_string(112, DISPLAY_STEER_Y, "d");
    ips200_show_float(120, DISPLAY_STEER_Y, (double)f->wheel_angle, 2, 1);
    ips200_show_string(160, DISPLAY_STEER_Y, "s");
    ips200_show_float(168, DISPLAY_STEER_Y, (double)f->target_angle, 3, 1);

    /* KEY2 开关电机，屏幕上要看得出来，不然不知道车什么时候会自己走 */
    ips200_show_string(DISPLAY_MOTOR_X, DISPLAY_MOTOR_Y,
                       f->motor_enabled ? "motor:ON " : "motor:OFF");
    ips200_show_string(DISPLAY_GRAY_X, DISPLAY_MOTOR_Y,
                       f->gray_visible ? "gray:ON " : "gray:OFF");
}

/* 页 1：电机 PID 参数调试。速度环还没搭，先只把页面占住。
 * KEY2 在这一页也能开关电机，所以状态要每圈刷新，不能只在进页时画一次。 */
static void render_page_motor_pid(const DisplayFrame *f)
{
    ips200_set_color(RGB565_WHITE, RGB565_BLACK);
    ips200_show_string(8, 8, "MOTOR PID");
    ips200_show_string(8, 40, "not implemented yet");
    ips200_show_string(8, 96, "KEY1 next page");
    ips200_show_string(8, 120, "KEY2 motor on/off");
    ips200_show_string(8, 144, "motor:");
    ips200_show_string(72, 144, f->motor_enabled ? "ON " : "OFF");
}

/* 页 2：舵机校准。角度没变就不重画，省掉整屏刷新的时间 */
static void render_page_servo(const DisplayFrame *f)
{
    if (!f->entered && f->calib_angle == drawn_angle)
    {
        return;
    }
    drawn_angle = f->calib_angle;

    ips200_set_color(RGB565_WHITE, RGB565_BLACK);
    ips200_show_string(8, 8, "SERVO CALIB");
    ips200_show_string(8, 48, "angle:");
    ips200_show_float(72, 48, (double)f->calib_angle, 5, 1);
    ips200_show_string(8, 96, "KEY3 +0.5   KEY4 -0.5");
    ips200_show_string(8, 120, "hold KEY3/KEY4 to speed up");
    ips200_show_string(8, 144, "KEY1 next page");
}

void display_init(void)
{
    ips200_set_dir(DISPLAY_DIR);    /* 必须先于 init，MADCTL 在 init 内按当前方向写入 */
    ips200_init(IPS200_TYPE_SPI);
    ips200_set_font(IPS200_8X16_FONT);
    ips200_set_color(RGB565_WHITE, RGB565_BLACK);
    ips200_clear();

    render_count = 0;
    gray_was_visible = true;
    drawn_angle = -1.0f;
    prev_valid = false;
    prev_aim_valid = false;
}

void display_render(const DisplayFrame *f)
{
    if (render_count++ % DISPLAY_DIV != 0)
    {
        return;
    }

    if (f->entered)
    {
        /* 上一页的文字会残留在灰度图没盖到的那两条边上，所以切页时整屏清一次 */
        ips200_clear();
    }

    switch (f->page)
    {
    case 0u:
        render_page_vision(f);
        break;
    case 1u:
        render_page_motor_pid(f);
        break;
    case 2u:
        render_page_servo(f);
        break;
    default:
        break;
    }
}
