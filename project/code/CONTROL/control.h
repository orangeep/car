#ifndef PROJECT_CONTROL_H
#define PROJECT_CONTROL_H

#include "zf_common_headfile.h"

#include <stdbool.h>

/* BENCH：标定台。串口发 l<n>/r<n> 单独设左右电机占空比，周期打印舵机角度、
 *        电机占空比和编码器计数，用来测电机死区和每转脉冲数。舵机全交给菜单第 3 页。
 * RUN  ：菜单第 1、2 页舵机跟图像识别走，第 3 页交给菜单手动摆。电机由菜单 KEY2
 *        启停，默认停着。
 */
#define CONTROL_MODE_BENCH  (0)
#define CONTROL_MODE_RUN    (1)
#define CONTROL_MODE        (CONTROL_MODE_RUN)

/* 开环巡航占空比。速度环搭好之后由 speed 算出来的值取代 */
#define MOTOR_DUTY_BASE     (1500)

/* 转向几何和舵机标定在 IMAGE/angle.h —— 目标角度由那里算好，这里只负责下发 */

void control_init(void);

/* 主循环每一圈调用一次 */
void control_update(void);

/* 菜单第 3 页要亲手摆舵机角度，置 true 后 control 不再下发角度，电机也强制停 */
void control_set_servo_override(bool enabled);

/* 菜单第 1、2 页按 KEY2 开关电机。置 false 立刻停转 */
void control_set_motor_enabled(bool enabled);
bool control_motor_enabled(void);

#endif
