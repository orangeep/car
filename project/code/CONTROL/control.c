#include "control.h"

#include "encoder.h"
#include "motor.h"
#include "servo.h"

#include "IMAGE/angle.h"
#include "IMAGE/center.h"

#include <stdbool.h>
#include <stdio.h>

static void enable_cycle_counter(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xc5acce55u;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

#if CONTROL_MODE == CONTROL_MODE_BENCH

static int32_t bench_left = 0;
static int32_t bench_right = 0;

static void bench_apply_line(const char *line)
{
    char target = 0;
    int32_t value = 0;
    bool negative = false;
    const char *p = line;

    if (*p == 'l' || *p == 'L')
    {
        target = 'l';
        ++p;
    }
    else if (*p == 'r' || *p == 'R')
    {
        target = 'r';
        ++p;
    }
    else
    {
        /* 舵机归调试菜单管，这里只认 l/r */
        return;
    }

    if (*p == '-')
    {
        negative = true;
        ++p;
    }
    if (*p < '0' || *p > '9')
    {
        return;
    }
    while (*p >= '0' && *p <= '9')
    {
        if (value > 99999)
        {
            return;
        }
        value = value * 10 + (*p - '0');
        ++p;
    }
    if (negative)
    {
        value = -value;
    }

    if (target == 'l')
    {
        bench_left = value;
        motor_set_pwm(bench_left, bench_right);
    }
    else
    {
        bench_right = value;
        motor_set_pwm(bench_left, bench_right);
    }
}

static void bench_poll(void)
{
    static char line[24];
    static uint32_t line_len = 0;
    uint8_t buff[32];
    const uint32_t len = debug_read_ring_buffer(buff, sizeof(buff));

    for (uint32_t i = 0; i < len; ++i)
    {
        const char c = (char)buff[i];
        if (c == '\r' || c == '\n')
        {
            if (line_len > 0)
            {
                line[line_len] = '\0';
                bench_apply_line(line);
                line_len = 0;
            }
        }
        else if (line_len < sizeof(line) - 1)
        {
            line[line_len++] = c;
        }
    }
}

static void bench_report(void)
{
    static uint32_t last_cycle = 0;
    const uint32_t now = DWT->CYCCNT;

    if (last_cycle == 0)
    {
        last_cycle = now;
        return;
    }
    if ((uint32_t)(now - last_cycle) < (uint32_t)(SystemCoreClock / 5u))
    {
        return;
    }
    last_cycle = now;

    /* IAR 的 printf 打浮点要额外开库支持，这里统一按 0.1 度打整数 */
    const int tenths = (int)(servo_get_angle() * 10.0f + 0.5f);
    printf("servo:%d.%ddeg  motorL:%ld  motorR:%ld  encL:%d  encR:%d\r\n",
           tenths / 10, tenths % 10, (long)bench_left, (long)bench_right,
           (int)encoder_get_left(), (int)encoder_get_right());
}

#endif

static bool servo_override = false;
static bool motor_enabled = false;

void control_set_servo_override(bool enabled)
{
    servo_override = enabled;
}

void control_set_motor_enabled(bool enabled)
{
    motor_enabled = enabled;
}

bool control_motor_enabled(void)
{
    return motor_enabled;
}

#if CONTROL_MODE == CONTROL_MODE_RUN

/* 速度环还没搭，这里按开环占空比直接下发。搭好之后换成 speed_update() 的输出，
 * 接口就按这个签名留在这里。 */
static void drive(int32_t target_duty)
{
    motor_set_pwm(target_duty, target_duty);
}

static void run_update(void)
{
    if (servo_override)
    {
        /* 菜单第 3 页在亲手摆舵机，电机不能转 */
        drive(0);
        return;
    }

    if (!aim_ok)
    {
        /* 中线丢了就回正并停车，不然会盲跑 */
        drive(0);
        servo_set_angle(SERVO_ANGLE_MID);
        return;
    }

    servo_set_angle(angle_get_target_angle());
    drive(motor_enabled ? MOTOR_DUTY_BASE : 0);
}

#endif

void control_init(void)
{
    enable_cycle_counter();
    servo_init();
    motor_init();
    encoder_init();
    servo_set_angle(SERVO_ANGLE_MID);

#if CONTROL_MODE == CONTROL_MODE_BENCH
    printf("\r\n[control] BENCH mode\r\n"
           "  l<n>   set left motor duty\r\n"
           "  r<n>   set right motor duty\r\n"
           "  end every command with Enter\r\n");
#else
    printf("\r\n[control] RUN mode, motor off until KEY2\r\n");
#endif
}

void control_update(void)
{
#if CONTROL_MODE == CONTROL_MODE_BENCH
    bench_poll();
    bench_report();
#else
    run_update();
#endif
}
