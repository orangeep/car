#include "debug.h"

#include "servo.h"

#define CALIB_ANGLE_STEP    (0.5f)
#define CALIB_ANGLE_START   (90.0f)

static float calib_angle = CALIB_ANGLE_START;
static bool calib_active = false;

void servo_calib_update(bool key3, bool key3_repeat, bool key4, bool key4_repeat)
{
    if (!calib_active)
    {
        /* 接手时从 control 最后下发的角度起算，切页的瞬间舵机不会跳 */
        calib_angle = servo_get_angle();
        calib_active = true;
    }

    if (key3 || key3_repeat)
    {
        calib_angle += CALIB_ANGLE_STEP;
    }
    if (key4 || key4_repeat)
    {
        calib_angle -= CALIB_ANGLE_STEP;
    }

    if (calib_angle > SERVO_ANGLE_MAX)
    {
        calib_angle = SERVO_ANGLE_MAX;
    }
    if (calib_angle < SERVO_ANGLE_MIN)
    {
        calib_angle = SERVO_ANGLE_MIN;
    }

    servo_set_angle(calib_angle);
}

float servo_calib_get_angle(void)
{
    return calib_angle;
}

void servo_calib_release(void)
{
    calib_active = false;
}
