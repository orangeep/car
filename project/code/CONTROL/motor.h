#ifndef PROJECT_MOTOR_H
#define PROJECT_MOTOR_H

#include "zf_common_headfile.h"

/* DRV8701E 双驱，每路一个 PWM 加一个方向 GPIO。
 * 通道1 接 P09_1(方向) / P09_0(PWM)，通道2 接 P10_3(方向) / P10_2(PWM)。
 * 左右接反了就把 MOTOR_LEFT_* 和 MOTOR_RIGHT_* 两组宏对调。
 * 某个轮子正转方向反了，就把它对应的 MOTOR_x_FWD_LEVEL 改成 GPIO_LOW。 */
#define MOTOR_LEFT_DIR         (P09_1)
#define MOTOR_LEFT_PWM         (TCPWM_CH24_P09_0)
#define MOTOR_LEFT_FWD_LEVEL   (GPIO_HIGH)

#define MOTOR_RIGHT_DIR        (P10_3)
#define MOTOR_RIGHT_PWM        (TCPWM_CH30_P10_2)
#define MOTOR_RIGHT_FWD_LEVEL  (GPIO_HIGH)

#define MOTOR_PWM_HZ           (17000)

void motor_init(void);

/* 带符号占空比，正值前进、负值后退，超出 ±PWM_DUTY_MAX 的部分自动夹住 */
void motor_set_pwm(int32_t left, int32_t right);

#endif
