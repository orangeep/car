#ifndef PROJECT_DISPLAY_SHARED_FRAME_H
#define PROJECT_DISPLAY_SHARED_FRAME_H

#include "zf_common_headfile.h"

#include "IMAGE/image.h"

#include <stdbool.h>
#include <stdint.h>

/* CM7_0 每圈把渲染要用的数据填进这个结构，CM7_1 照着画屏、发图传。
 * 菜单状态机留在 CM7_0，所以这里只有「显示快照」，没有任何命令。 */
typedef struct
{
    /* ---- 菜单状态 ---- */
    uint8_t  page;               /* menu_page_t 的数值 */
    uint8_t  entered;            /* 本圈刚翻页，需要整屏重画 */
    uint8_t  motor_enabled;
    uint8_t  gray_visible;

    /* ---- 页 0 文字行：纯跟踪中间量，长度单位厘米，角度单位度 ---- */
    float    aim_x_cm;
    float    aim_y_cm;
    float    wheel_angle;
    float    target_angle;

    /* ---- 页 0 文字行：fps / p us / L / R / lost ---- */
    uint32_t fps;
    uint32_t process_us;
    int32_t  left_num;
    int32_t  right_num;
    uint8_t  line_lost;

    /* ---- 页 2：舵机校准角 ---- */
    float    calib_angle;

    /* ---- overlay ---- */
    int32_t  scan_start_y;
    int32_t  effective_bottom_row;
    int32_t  white_x;
    int32_t  white_y;
    int32_t  white_len;
    int32_t  left_start_x;
    int32_t  left_start_y;
    int32_t  right_start_x;
    int32_t  right_start_y;
    uint8_t  left_start_found;
    uint8_t  right_start_found;

    /* ---- 鸟瞰投影：CM7_1 用这两个矩阵自己算单应变换。
     * bird_mat 是相机 → 鸟瞰，raw_mat 是它的逆，画滤波线回原始图像时要用 ---- */
    float    bird_mat[3][3];
    float    raw_mat[3][3];
    uint8_t  projection_ready;
    float    aim_x;
    float    aim_y;
    uint8_t  aim_ok;

    /* ---- 图传专用：CM7_1 打包 TCVF 时要填，屏幕不显示。
     * 这些量原来只在 CM7_0 的 center.c / image.c 里，CM7_1 拿不到，
     * 所以必须跟着快照一起传过来 ---- */
    int32_t  aim_id;
    float    err;
    float    aim_distance;
    float    car_x;
    float    car_y;
    int32_t  pixel_per_meter;

    /* ---- 线数据 ---- */
    int32_t  left_line[IMG_PTS][2];
    int32_t  right_line[IMG_PTS][2];
    float    left_bird[IMG_PTS][2];
    float    right_bird[IMG_PTS][2];
    float    left_filt[IMG_PTS][2];
    float    right_filt[IMG_PTS][2];
    float    mid[RIGHT_OUT_PTS][2];
    int32_t  left_bird_num;
    int32_t  right_bird_num;
    int32_t  left_filt_num;
    int32_t  right_filt_num;
    int32_t  mid_num;

    /* ---- 灰度图 ---- */
    uint8_t  gray[IMAGE_H][IMAGE_W];
} DisplayFrame;

/* CM7_0 侧：填一帧并发布。抢不到 IPC 锁就整帧跳过。 */
void display_publish(uint8_t page, bool entered);

/* CM7_1 侧：取最新一帧。序号没变或数据不合法返回 false。 */
bool display_fetch(DisplayFrame *out);

#endif
