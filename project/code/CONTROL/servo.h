#ifndef PROJECT_SERVO_H
#define PROJECT_SERVO_H

#include "zf_common_headfile.h"

/* 舵机信号线接 P00_3，50Hz。PWM_DUTY_MAX(10000) 对应 20ms，1 个计数 = 2us。
 * 角度按逐飞舵机例程换算：0 度 0.5ms、90 度 1.5ms、180 度 2.5ms。
 *
 * 下面这两个边界是舵机规格的电范围，不是前轮的机械行程。前轮能转到哪由调用方
 * 自己夹：标定页扫全范围找极限，RUN 模式夹在 control.h 的 SERVO_ANGLE_MIN/MAX_STEER。 */
#define SERVO_ANGLE_MIN  (0.0f)
#define SERVO_ANGLE_MAX  (180.0f)

void servo_init(void);

/* angle 夹到 [SERVO_ANGLE_MIN, SERVO_ANGLE_MAX] 后输出 */
void servo_set_angle(float angle);
float servo_get_angle(void);

#endif
