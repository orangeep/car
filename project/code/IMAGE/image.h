#ifndef PROJECT_IMAGE_H
#define PROJECT_IMAGE_H

#include "zf_common_headfile.h"

#include <stdbool.h>
#include <stdint.h>

#define IMAGE_W (188)
#define IMAGE_H (120)
/* 每条边线最多记录的点数，爬线可能提前结束 */
#define IMG_PTS (120)
/* 环岛补线等场景的工作线采样容量 */
#define RIGHT_OUT_PTS (2 * IMG_PTS)

/* 鸟瞰画布：屏幕下方 240x148，每像素 IMAGE_BIRD_SCALE 厘米，车固定在底部中央。
 * 1.0 时画布横向覆盖 +-120cm、纵向覆盖车前 143cm，放不下更远的赛道。
 * 画布顶在 172 是给上面三行文字让位。
 * 绘制已经搬到 CM7_1 的 display.c，两个核必须用同一组值，否则鸟瞰图会和文字重叠。 */
#define IMAGE_BIRD_X          (0)
#define IMAGE_BIRD_Y          (172)
#define IMAGE_BIRD_W          (240)
#define IMAGE_BIRD_H          (148)
#define IMAGE_BIRD_SCALE      (1.0f)
#define IMAGE_BIRD_CAR_X      (120)
#define IMAGE_BIRD_CAR_Y      (315)
/* 鸟瞰参考网格间距，厘米 */
#define IMAGE_BIRD_GRID_CM    (50.0f)

#if IMAGE_W != MT9V03X_W || IMAGE_H != MT9V03X_H
#error "IMAGE_W/IMAGE_H 必须与 MT9V03X_W/MT9V03X_H 一致"
#endif

/* 稳定的一帧灰度图，按 [行][列] 访问 */
extern uint8_t gray_image[IMAGE_H][IMAGE_W];

/* 源码参数：crop 表示底部裁掉的行数 */
extern int crop;
extern int scan_half;
/* 白色赛道列的搜索结果：列号、该列白色区域的顶端行、长度 */
extern int white_x;
extern int white_y;
extern int white_len;

/* 被接受的爬线种子点，位于 left_line/right_line 第一个点之前 */
extern int left_start_x;
extern int left_start_y;
extern int right_start_x;
extern int right_start_y;
extern bool left_start_found;
extern bool right_start_found;

/* 只有前 left_num/right_num 个点属于当前帧 */
extern int left_line[IMG_PTS][2];
extern int right_line[IMG_PTS][2];
extern int left_num;
extern int right_num;

/* 鸟瞰坐标，以及平滑后按固定间距重采样的线 */
extern float left_bird[IMG_PTS][2];
extern float right_bird[IMG_PTS][2];
extern int left_bird_num;
extern int right_bird_num;
extern float left_filt[IMG_PTS][2];
extern float right_filt[IMG_PTS][2];
extern int left_filt_num;
extern int right_filt_num;
extern float sample_dist;     /* 重采样点间距，单位米 */
extern int pixel_per_meter;   /* 鸟瞰图比例：1 像素对应的厘米数倒数 */

void image_clock_init(void);
void image_init(void);

/* 摄像头 DMA 完成中断里调用：拷贝一帧完整图像 */
void image_capture(const uint8_t *image);
/* 主循环调用：有待处理的一帧时处理并返回 true */
bool image_process(void);

/* 灰度图占显示耗时的九成以上，关掉能明显缩短主循环一圈的时间。
 * 关掉后鸟瞰图和文字照常刷新，屏幕上方保留最后一帧灰度图直到重新打开 */
void image_set_gray_visible(bool visible);
bool image_gray_visible(void);

int image_get_effective_image_height(void);
/* 白色列搜索与近处边线搜索共用的起始行 */
int image_get_scan_start_y(void);
int image_get_effective_bottom_row(void);

/* 没有亮样本时回退到图像中线，没有边线时长度为 0 */
bool find_white(void);

/* 5x5 窗口的左右手爬线，far 在源码里未使用 */
int trace_line(bool left, int start_x, int start_y, int line[][2], bool far);

/* 从 white_x 出发找连续两个暗点当种子，爬线点数达标才接受 */
void scan_lines(void);

/* 左右两边点数都不足时为 true，后续接控制时当刹车条件 */
bool image_line_lost(void);

/* 用标定矩阵初始化投影，只需在启动时成功一次 */
bool image_projection_init(void);
bool image_to_bird(float x, float y, float *bird_x, float *bird_y);
bool image_to_raw(float x, float y, float *raw_x, float *raw_y);
const float (*image_get_raw_projection(void))[3];

/* 鸟瞰投影矩阵（相机 → 鸟瞰）和它是否已标定好。
 * image.c 里的 bird_mat / projection_ready 是 static，CM7_1 只能靠这两个访问器拿到 */
void image_get_bird_mat(float out[3][3]);
bool image_projection_ready(void);

void to_bird(void);
void filter_lines(void);

/* 供近线与环岛补线共用：按 sample_dist 重采样，points 容量至少为 limit */
int image_resample_line_in_place(float points[][2], int count);
int image_resample_line_limit(float points[][2], int count, int limit);

uint32_t image_get_process_us(void);
uint32_t image_get_fps(void);

#endif
