#include "debug.h"

#include "servo.h"
#include "CONTROL/control.h"
#include "IMAGE/angle.h"
#include "IMAGE/image.h"

#define CALIB_ANGLE_STEP    (0.5f)
#define CALIB_ANGLE_START   (90.0f)

/* 视觉页文字区第三行，紧贴 image.c 那两行下面 */
#define VISION_STEER_Y      (156)
/* 电机开关状态写在 image.c 第二行 p us 后面的空位里 */
#define VISION_MOTOR_X      (96)
#define VISION_MOTOR_Y      (140)
/* 灰度图开关紧跟其后，8 个字符正好贴到屏幕右边界 */
#define VISION_GRAY_X       (176)

static float calib_angle = CALIB_ANGLE_START;    /* 进第 3 页时会被当前舵机角度覆盖 */
static float drawn_angle = -1.0f;

/* 页 0：灰度图爬线 + 鸟瞰图，整页就是原来 image_show 的内容。
 * 下面补一行纯跟踪的中间量：x 是预瞄点相对车身中轴线的横向偏移（右为正）， */
void debug_page_vision(bool entered, bool key3)
{
    (void)entered;

    if (key3)
    {
        image_set_gray_visible(!image_gray_visible());
    }

    image_show();

    ips200_set_color(RGB565_WHITE, RGB565_BLACK);
    ips200_show_string(0, VISION_STEER_Y, "x");
    ips200_show_float(8, VISION_STEER_Y, (double)(angle_get_aim_x() * 100.0f), 3, 1);
    ips200_show_string(56, VISION_STEER_Y, "y");
    ips200_show_float(64, VISION_STEER_Y, (double)(angle_get_aim_y() * 100.0f), 3, 1);
    ips200_show_string(112, VISION_STEER_Y, "d");
    ips200_show_float(120, VISION_STEER_Y, (double)angle_get_wheel_angle(), 2, 1);
    ips200_show_string(160, VISION_STEER_Y, "s");
    ips200_show_float(168, VISION_STEER_Y, (double)angle_get_target_angle(), 3, 1);

    /* KEY2 开关电机，屏幕上要看得出来，不然不知道车什么时候会自己走 */
    ips200_show_string(VISION_MOTOR_X, VISION_MOTOR_Y,
                       control_motor_enabled() ? "motor:ON " : "motor:OFF");
    ips200_show_string(VISION_GRAY_X, VISION_MOTOR_Y,
                       image_gray_visible() ? "gray:ON " : "gray:OFF");
}

/* 页 1：电机 PID 参数调试。速度环还没搭，先只把页面占住。
 * KEY2 在这一页也能开关电机，所以状态要每圈刷新，不能只在进页时画一次。 */
void debug_page_motor_pid(bool entered)
{
    (void)entered;

    ips200_set_color(RGB565_WHITE, RGB565_BLACK);
    ips200_show_string(8, 8, "MOTOR PID");
    ips200_show_string(8, 40, "not implemented yet");
    ips200_show_string(8, 96, "KEY1 next page");
    ips200_show_string(8, 120, "KEY2 motor on/off");
    ips200_show_string(8, 144, "motor:");
    ips200_show_string(72, 144, control_motor_enabled() ? "ON " : "OFF");
}

/* 页 2：舵机校准。KEY_3 加 0.5 度，KEY_4 减 0.5 度，长按后连发 */
void debug_page_servo(bool entered, bool key3, bool key3_repeat,
                      bool key4, bool key4_repeat)
{
    if (entered)
    {
        /* 接手时从 control 最后下发的角度起算，切页的瞬间舵机不会跳 */
        calib_angle = servo_get_angle();
        drawn_angle = -1.0f;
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

    if (!entered && calib_angle == drawn_angle)
    {
        return;
    }
    drawn_angle = calib_angle;

    ips200_set_color(RGB565_WHITE, RGB565_BLACK);
    ips200_show_string(8, 8, "SERVO CALIB");
    ips200_show_string(8, 48, "angle:");
    ips200_show_float(72, 48, (double)calib_angle, 5, 1);
    ips200_show_string(8, 96, "KEY3 +0.5   KEY4 -0.5");
    ips200_show_string(8, 120, "hold KEY3/KEY4 to speed up");
    ips200_show_string(8, 144, "KEY1 next page");
}
