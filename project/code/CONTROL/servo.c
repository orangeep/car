#include "servo.h"

#define SERVO_PWM_CH      (TCPWM_CH13_P00_3)
#define SERVO_PWM_HZ      (50)

#define SERVO_ANGLE_INIT  (97.5f)

static float servo_angle = SERVO_ANGLE_INIT;

/* 逐飞舵机例程的换算：0 度对应 0.5ms，90 度对应 1.5ms，180 度对应 2.5ms */
static int32_t angle_to_duty(float angle)
{
    const float duty_per_ms = (float)PWM_DUTY_MAX / (1000.0f / (float)SERVO_PWM_HZ);
    return (int32_t)(duty_per_ms * (0.5f + angle / 90.0f) + 0.5f);
}

void servo_init(void)
{
    servo_angle = SERVO_ANGLE_INIT;
    pwm_init(SERVO_PWM_CH, SERVO_PWM_HZ, (uint32_t)angle_to_duty(servo_angle));
}

void servo_set_angle(float angle)
{
    if (angle < SERVO_ANGLE_MIN)
    {
        angle = SERVO_ANGLE_MIN;
    }
    if (angle > SERVO_ANGLE_MAX)
    {
        angle = SERVO_ANGLE_MAX;
    }

    servo_angle = angle;
    pwm_set_duty(SERVO_PWM_CH, (uint32_t)angle_to_duty(angle));
}

float servo_get_angle(void)
{
    return servo_angle;
}
