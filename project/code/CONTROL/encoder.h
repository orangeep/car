#ifndef PROJECT_ENCODER_H
#define PROJECT_ENCODER_H

#include "zf_common_headfile.h"

/* 带方向编码器，脉冲接 CH1、方向接 CH2。
 * 编码器1 = TC_CH58（P17_3 脉冲 / P17_4 方向），编码器2 = TC_CH27（P19_2 脉冲 / P19_3 方向）。
 * 左右接反了就把 ENCODER_LEFT_* 和 ENCODER_RIGHT_* 两组宏对调。 */
#define ENCODER_LEFT_INDEX     (TC_CH58_ENCODER)
#define ENCODER_LEFT_PULSE     (TC_CH58_ENCODER_CH1_P17_3)
#define ENCODER_LEFT_DIR       (TC_CH58_ENCODER_CH2_P17_4)

#define ENCODER_RIGHT_INDEX    (TC_CH27_ENCODER)
#define ENCODER_RIGHT_PULSE    (TC_CH27_ENCODER_CH1_P19_2)
#define ENCODER_RIGHT_DIR      (TC_CH27_ENCODER_CH2_P19_3)

void encoder_init(void);

/* 当前累计计数，不清零。手转车轮一圈读出来的差值就是每转脉冲数。 */
int16_t encoder_get_left(void);
int16_t encoder_get_right(void);

#endif
