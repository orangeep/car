#ifndef PROJECT_KEY_H
#define PROJECT_KEY_H

#include "zf_common_headfile.h"

#include <stdbool.h>

/* 主板四个按键，从上到下依次是 P20_0 ~ P20_3，上拉输入，按下为低电平。
 * 扫描和消抖直接用逐飞的 zf_device_key，这里只做三件事：
 *   1. 把逻辑键号映射到逐飞的下标 —— 逐飞库的 KEY_LIST 是 {P20_3, P20_2, P20_1, P20_0}，
 *      和主板丝印正好相反，所以 APP_KEY_1(P20_0) 对应逐飞的 KEY_4，依此类推；
 *   2. 把逐飞的短按标志锁存下来。逐飞的 KEY_SHORT_PRESS 只保留一个扫描周期，
 *      主循环单圈超过扫描周期就会漏键，所以在中断里先锁存再清；
 *   3. 长按期间按固定间隔产生重复脉冲。逐飞的长按阈值是 KEY_LONG_PRESS_PERIOD(1000ms)，
 *      进入长按后先补一个脉冲，之后每 APP_KEY_REPEAT_MS 再出一个。 */
typedef enum
{
    APP_KEY_1 = 0,      /* P20_0  切换菜单页 */
    APP_KEY_2,          /* P20_1  菜单第 1、2 页开关电机 */
    APP_KEY_3,          /* P20_2  舵机角度加 */
    APP_KEY_4,          /* P20_3  舵机角度减 */
    APP_KEY_COUNT
} app_key_t;

#define APP_KEY_SCAN_PERIOD_MS   (5)     /* 必须和 app_key_scan 的实际调用间隔一致 */
#define APP_KEY_REPEAT_MS        (200)   /* 长按重复间隔，200ms 即每秒 5 个脉冲 */

void app_key_init(void);

/* 放在 pit0_ch0_isr 里，每个扫描周期调用一次 */
void app_key_scan(void);

/* 按下并松开一次返回 true，同时清掉这次按键 */
bool app_key_pressed(app_key_t key_n);

/* 长按期间每个重复间隔返回一次 true，同时清掉这次脉冲 */
bool app_key_repeat(app_key_t key_n);

#endif
