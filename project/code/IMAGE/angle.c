#include "angle.h"

#include "center.h"
#include "image.h"

#include <math.h>

#define RAD_TO_DEG (57.29578f)

static float aim_offset_x = 0.0f;
static float aim_offset_y = 0.0f;
static float wheel_angle = 0.0f;
static float target_angle = SERVO_ANGLE_MID;

/* 转向角不能越过实测的机械极限，不然舵机一直顶死会发烫 */
static float clamp_steer(float angle)
{
    if (angle < SERVO_ANGLE_MIN_STEER)
    {
        return SERVO_ANGLE_MIN_STEER;
    }
    if (angle > SERVO_ANGLE_MAX_STEER)
    {
        return SERVO_ANGLE_MAX_STEER;
    }
    return angle;
}

/* 纯跟踪：以后轴中心为参考点，求让圆弧恰好穿过预瞄点的前轮转角。
 * 圆心在车横向 R 处，预瞄点 (x, y) 在圆上，所以 R = (x^2 + y^2) / (2x)，
 * tan(delta) = L / R。用 atan2 是为了 x、y 同时为 0 时不出现 NaN。 */
void angle_update(void)
{
    if (!aim_ok)
    {
        aim_offset_x = 0.0f;
        aim_offset_y = 0.0f;
        wheel_angle = 0.0f;
        target_angle = SERVO_ANGLE_MID;
        return;
    }

    const float x = (aim_x - car_x) / (float)pixel_per_meter;
    const float y = (car_y - aim_y) / (float)pixel_per_meter + VIEW_BOTTOM_TO_REAR_AXLE;

    aim_offset_x = x;
    aim_offset_y = y;
    wheel_angle = STEER_GAIN *
                  atan2f(2.0f * SERVO_WHEELBASE * x, x * x + y * y) * RAD_TO_DEG;
    target_angle = clamp_steer(SERVO_ANGLE_MID +
                               SERVO_STEER_SIGN * SERVO_LINK_RATIO * wheel_angle);
}

float angle_get_aim_x(void)
{
    return aim_offset_x;
}

float angle_get_aim_y(void)
{
    return aim_offset_y;
}

float angle_get_wheel_angle(void)
{
    return wheel_angle;
}

float angle_get_target_angle(void)
{
    return target_angle;
}
