#include "key.h"

/* 逻辑键号 -> 逐飞下标。逐飞库的 KEY_LIST 是 {P20_3, P20_2, P20_1, P20_0}，
 * 和主板丝印相反；库里改了 KEY_LIST 就要同步改这张表。 */
static const key_index_enum zf_index[APP_KEY_COUNT] = {
    KEY_4,      /* APP_KEY_1 = P20_0 */
    KEY_3,      /* APP_KEY_2 = P20_1 */
    KEY_2,      /* APP_KEY_3 = P20_2 */
    KEY_1       /* APP_KEY_4 = P20_3 */
};

static volatile bool key_latch[APP_KEY_COUNT];
static volatile bool key_repeat_latch[APP_KEY_COUNT];
static uint32_t key_repeat_ms[APP_KEY_COUNT];

void app_key_init(void)
{
    for (int i = 0; i < APP_KEY_COUNT; ++i)
    {
        key_latch[i] = false;
        key_repeat_latch[i] = false;
        key_repeat_ms[i] = 0;
    }

    key_init(APP_KEY_SCAN_PERIOD_MS);
    pit_ms_init(PIT_CH0, APP_KEY_SCAN_PERIOD_MS);
}

void app_key_scan(void)
{
    key_scanner();

    for (int i = 0; i < APP_KEY_COUNT; ++i)
    {
        const key_state_enum state = key_get_state(zf_index[i]);

        if (KEY_SHORT_PRESS == state)
        {
            key_latch[i] = true;
            /* 只清短按。长按状态必须留着，逐飞靠它判断松开时该不该再报一次短按 */
            key_clear_state(zf_index[i]);
            key_repeat_ms[i] = 0;
        }
        else if (KEY_LONG_PRESS == state)
        {
            if (key_repeat_ms[i] == 0)
            {
                /* 刚满长按阈值，先补一个脉冲 */
                key_repeat_latch[i] = true;
                key_repeat_ms[i] = APP_KEY_REPEAT_MS;
            }
            else
            {
                key_repeat_ms[i] -= APP_KEY_SCAN_PERIOD_MS;
                if (key_repeat_ms[i] == 0)
                {
                    key_repeat_latch[i] = true;
                    key_repeat_ms[i] = APP_KEY_REPEAT_MS;
                }
            }
        }
        else
        {
            key_repeat_ms[i] = 0;
        }
    }
}

bool app_key_pressed(app_key_t key_n)
{
    if (key_latch[key_n])
    {
        key_latch[key_n] = false;
        return true;
    }

    return false;
}

bool app_key_repeat(app_key_t key_n)
{
    if (key_repeat_latch[key_n])
    {
        key_repeat_latch[key_n] = false;
        return true;
    }

    return false;
}
