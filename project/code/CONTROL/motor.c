#include "motor.h"

static int32_t clamp_duty(int32_t value)
{
    if (value > (int32_t)PWM_DUTY_MAX)
    {
        return (int32_t)PWM_DUTY_MAX;
    }
    if (value < -(int32_t)PWM_DUTY_MAX)
    {
        return -(int32_t)PWM_DUTY_MAX;
    }
    return value;
}

static void set_one(gpio_pin_enum dir_pin, pwm_channel_enum pwm_ch,
                    gpio_level_enum fwd_level, int32_t duty)
{
    if (duty >= 0)
    {
        gpio_set_level(dir_pin, fwd_level);
        pwm_set_duty(pwm_ch, (uint32_t)duty);
    }
    else
    {
        gpio_set_level(dir_pin, (fwd_level == GPIO_HIGH) ? GPIO_LOW : GPIO_HIGH);
        pwm_set_duty(pwm_ch, (uint32_t)(-duty));
    }
}

void motor_init(void)
{
    gpio_init(MOTOR_LEFT_DIR, GPO, GPIO_LOW, GPO_PUSH_PULL);
    pwm_init(MOTOR_LEFT_PWM, MOTOR_PWM_HZ, 0);
    gpio_init(MOTOR_RIGHT_DIR, GPO, GPIO_LOW, GPO_PUSH_PULL);
    pwm_init(MOTOR_RIGHT_PWM, MOTOR_PWM_HZ, 0);
}

void motor_set_pwm(int32_t left, int32_t right)
{
    set_one(MOTOR_LEFT_DIR, MOTOR_LEFT_PWM, MOTOR_LEFT_FWD_LEVEL, clamp_duty(left));
    set_one(MOTOR_RIGHT_DIR, MOTOR_RIGHT_PWM, MOTOR_RIGHT_FWD_LEVEL, clamp_duty(right));
}
