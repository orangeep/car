#ifndef PROJECT_DEBUG_H
#define PROJECT_DEBUG_H

#include "zf_common_headfile.h"

#include <stdbool.h>

/* 舵机校准页的按键逻辑。绘制已经搬去 CM7_1 的 display.c，
 * CM7_0 这边只负责加减角度、夹限位、下发舵机。 */
void servo_calib_update(bool key3, bool key3_repeat, bool key4, bool key4_repeat);

float servo_calib_get_angle(void);

/* 离开第 3 页时调用，下一次进来重新接手当前舵机角度 */
void servo_calib_release(void);

#endif
