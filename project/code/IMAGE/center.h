#ifndef PROJECT_CENTER_H
#define PROJECT_CENTER_H

#include "image.h"

#include <stdbool.h>
#include <stdint.h>

/* 中线，鸟瞰坐标，按 sample_dist 等距重采样 */
extern float mid[RIGHT_OUT_PTS][2];
extern int mid_num;

/* 赛道宽度，单位米 */
extern float road_width;
/* 预瞄距离，单位米 */
extern float aim_distance;

/* 预瞄误差，单位度；guide 是 clip 到 ±150 后的值 */
extern float err;
extern float guide;
extern int aim_id;
extern float aim_x, aim_y;
extern float car_x, car_y;
extern bool aim_ok;

void generate_center_line(void);
void calc_error(void);
/* 每帧在 image_process() 之后调用一次 */
void center_update(void);

#endif
