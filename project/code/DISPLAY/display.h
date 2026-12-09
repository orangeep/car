#ifndef PROJECT_DISPLAY_DISPLAY_H
#define PROJECT_DISPLAY_DISPLAY_H

#include "shared_frame.h"

/* 每几帧渲染一次。原来的 IMAGE_SHOW_DIV = 5 是给 CM7_0 省时间用的，
 * 搬过来之后没有意义了；默认 2 相当于把显示帧率从 10 Hz 提到 25 Hz。
 * SPI1 带宽不够时调大。 */
#define DISPLAY_DIV     (2)

/* CM7_1 侧调用一次：初始化屏幕并清零本地绘制状态 */
void display_init(void);

/* 把一帧快照画到 IPS200 上 */
void display_render(const DisplayFrame *f);

#endif
