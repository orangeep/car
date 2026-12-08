#include "menu.h"

#include "key.h"
#include "CONTROL/control.h"
#include "CONTROL/debug.h"

#include <stdbool.h>

static menu_page_t current_page = MENU_PAGE_VISION;
static bool page_entered = true;

void menu_init(void)
{
    current_page = MENU_PAGE_VISION;
    page_entered = true;
    control_set_servo_override(false);
    control_set_motor_enabled(false);
}

void menu_update(void)
{
    /* 四个键的锁存每圈都要无条件读掉：没读走的会留到翻页后误触发。
     * KEY1 翻页；KEY2 在第 1、2 页开关电机；KEY3 第 1 页开关灰度图、
     * 第 3 页加角度；KEY4 只有第 3 页减角度。 */
    const bool key1 = app_key_pressed(APP_KEY_1);
    const bool key2 = app_key_pressed(APP_KEY_2);
    const bool key3 = app_key_pressed(APP_KEY_3);
    const bool key4 = app_key_pressed(APP_KEY_4);
    const bool key3_repeat = app_key_repeat(APP_KEY_3);
    const bool key4_repeat = app_key_repeat(APP_KEY_4);

    if (key1)
    {
        current_page = (menu_page_t)(((int)current_page + 1) % (int)MENU_PAGE_COUNT);
        page_entered = true;
        /* 舵机校准页要亲手摆角度，停在那一页时让 control 别再下发 */
        control_set_servo_override(current_page == MENU_PAGE_SERVO);
        if (current_page == MENU_PAGE_SERVO)
        {
            /* 手动摆舵机的时候电机不能转，否则车会自己走 */
            control_set_motor_enabled(false);
        }
    }

    /* 第 3 页在手动摆舵机，电机必须停着，KEY2 在这一页无效 */
    if (key2 && current_page != MENU_PAGE_SERVO)
    {
        control_set_motor_enabled(!control_motor_enabled());
    }

    if (page_entered)
    {
        /* 上一页的文字会残留在灰度图没盖到的那两条边上，所以切页时整屏清一次 */
        ips200_clear();
    }

    switch (current_page)
    {
    case MENU_PAGE_VISION:
        debug_page_vision(page_entered, key3);
        break;

    case MENU_PAGE_MOTOR_PID:
        debug_page_motor_pid(page_entered);
        break;

    case MENU_PAGE_SERVO:
        debug_page_servo(page_entered, key3, key3_repeat, key4, key4_repeat);
        break;

    default:
        break;
    }

    page_entered = false;
}

menu_page_t menu_current_page(void)
{
    return current_page;
}
