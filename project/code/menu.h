#ifndef PROJECT_MENU_H
#define PROJECT_MENU_H

#include "zf_common_headfile.h"

/* 调试菜单的三个页面，KEY_1 每按一次往后翻一页，翻到最后回到第一页。
 * KEY_2 在第 1、2 页开关电机；第 3 页在手动摆舵机，电机强制停。 */
typedef enum
{
    MENU_PAGE_VISION = 0,   /* 灰度图爬线 + 鸟瞰图 */
    MENU_PAGE_MOTOR_PID,    /* 电机 PID 参数调试 */
    MENU_PAGE_SERVO,        /* 舵机校准 */
    MENU_PAGE_COUNT
} menu_page_t;

void menu_init(void);

/* 主循环每一圈调用一次：读按键、切页、画当前页 */
void menu_update(void);

menu_page_t menu_current_page(void);

#endif
