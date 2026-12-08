#ifndef PROJECT_DEBUG_H
#define PROJECT_DEBUG_H

#include "zf_common_headfile.h"

#include <stdbool.h>

/* 调试菜单三个页面的具体内容。entered 表示这一页刚被切进来，需要整页重画；
 * 之后每一圈都会被调用，所以静态文字只在 entered 时画一次。
 *
 * 按键由 menu.c 统一读掉再传进来：没人读的锁存会留到翻页后误触发。 */
void debug_page_vision(bool entered, bool key3);
void debug_page_motor_pid(bool entered);
void debug_page_servo(bool entered, bool key3, bool key3_repeat,
                      bool key4, bool key4_repeat);

#endif
