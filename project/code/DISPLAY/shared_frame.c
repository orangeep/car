#include "shared_frame.h"

#include "IMAGE/center.h"
#include "IMAGE/angle.h"
#include "CONTROL/control.h"
#include "CONTROL/debug.h"

#include <string.h>

#if defined(__ICCARM__)
#include "cy_device_headers.h"
#include "ipc/cy_ipc_config.h"
#include "ipc/cy_ipc_drv.h"
#endif

#if !defined(CY_CORE_CM7_0) && !defined(CY_CORE_CM7_1)
#error "shared_frame.c must be built with CY_CORE_CM7_0 or CY_CORE_CM7_1 defined."
#endif

/* CM7_0 放共享快照的 SRAM 范围 */
#define DISPLAY_SHARED_SRAM_BASE   (0x28020000u)
#define DISPLAY_SHARED_SRAM_END    (0x28080000u)

/* 主机测试专用：x86-64 的指针塞不进 32 位 IPC 邮箱，会被截断成野指针。
 * 测试时 publish 往邮箱写一个占位地址，真指针走这个旁路；地址范围校验两边照常跑。
 * 目标板是 32 位，不定义 DISPLAY_SKIP_ADDRESS_CHECK，这一段整个不参与编译。 */
#if defined(DISPLAY_SKIP_ADDRESS_CHECK)
#define DISPLAY_TEST_PLACEHOLDER_ADDR  (DISPLAY_SHARED_SRAM_BASE)
extern const void *display_test_frame;
#endif

static volatile stc_IPC_STRUCT_t *display_ipc(void)
{
    return Cy_IPC_Drv_GetIpcBaseAddress(CY_IPC_CHAN_PIPE_EP1);
}

#if defined(CY_CORE_CM7_0)

/* 32 字节对齐，CM7_1 侧按 cache line 整行 invalidate */
#if defined(__ICCARM__)
#pragma data_alignment = 32
static DisplayFrame shared_frame;
#elif defined(__GNUC__)
static DisplayFrame shared_frame __attribute__((aligned(32)));
#else
static DisplayFrame shared_frame;
#endif

static uint32_t frame_seq;

static void fill_frame(DisplayFrame *f, uint8_t page, bool entered)
{
    f->page          = page;
    f->entered       = entered ? 1u : 0u;
    f->motor_enabled = control_motor_enabled() ? 1u : 0u;
    f->gray_visible  = image_gray_visible() ? 1u : 0u;

    /* angle_get_aim_x/y 的单位是米，显示按厘米 */
    f->aim_x_cm      = angle_get_aim_x() * 100.0f;
    f->aim_y_cm      = angle_get_aim_y() * 100.0f;
    f->wheel_angle   = angle_get_wheel_angle();
    f->target_angle  = angle_get_target_angle();

    f->fps           = image_get_fps();
    f->process_us    = image_get_process_us();
    f->left_num      = left_num;
    f->right_num     = right_num;
    f->line_lost     = image_line_lost() ? 1u : 0u;

    f->calib_angle   = servo_calib_get_angle();

    f->scan_start_y         = image_get_scan_start_y();
    f->effective_bottom_row = image_get_effective_bottom_row();
    f->white_x              = white_x;
    f->white_y              = white_y;
    f->white_len            = white_len;
    f->left_start_x         = left_start_x;
    f->left_start_y         = left_start_y;
    f->right_start_x        = right_start_x;
    f->right_start_y        = right_start_y;
    f->left_start_found     = left_start_found ? 1u : 0u;
    f->right_start_found    = right_start_found ? 1u : 0u;

    image_get_bird_mat(f->bird_mat);
    f->projection_ready = image_projection_ready() ? 1u : 0u;
    {
        /* 没标定好时访问器返回 NULL，这时两个矩阵都清零，
         * CM7_1 那边的 project() 会因为分母为 0 直接判失败 */
        const float (*raw)[3] = image_get_raw_projection();
        if (raw != NULL)
        {
            memcpy(f->raw_mat, raw, sizeof(f->raw_mat));
        }
        else
        {
            memset(f->raw_mat, 0, sizeof(f->raw_mat));
        }
    }
    f->aim_x            = aim_x;
    f->aim_y            = aim_y;
    f->aim_ok           = aim_ok ? 1u : 0u;

    f->aim_id           = aim_id;
    f->err              = err;
    f->aim_distance     = aim_distance;
    f->car_x            = car_x;
    f->car_y            = car_y;
    f->pixel_per_meter  = pixel_per_meter;

    memcpy(f->left_line,  left_line,  sizeof(f->left_line));
    memcpy(f->right_line, right_line, sizeof(f->right_line));
    memcpy(f->left_bird,  left_bird,  sizeof(f->left_bird));
    memcpy(f->right_bird, right_bird, sizeof(f->right_bird));
    memcpy(f->left_filt,  left_filt,  sizeof(f->left_filt));
    memcpy(f->right_filt, right_filt, sizeof(f->right_filt));
    memcpy(f->mid,        mid,        sizeof(f->mid));
    f->left_bird_num  = left_bird_num;
    f->right_bird_num = right_bird_num;
    f->left_filt_num  = left_filt_num;
    f->right_filt_num = right_filt_num;
    f->mid_num        = mid_num;

    memcpy(f->gray, gray_image, sizeof(f->gray));
}

void display_publish(uint8_t page, bool entered)
{
    volatile stc_IPC_STRUCT_t *channel = display_ipc();
    if (Cy_IPC_Drv_LockAcquire(channel) != CY_IPC_DRV_SUCCESS)
    {
        return;   /* CM7_1 还没取走上一帧，这一帧整帧丢掉 */
    }

    fill_frame(&shared_frame, page, entered);
    SCB_CleanDCache_by_Addr(&shared_frame, sizeof(shared_frame));
    __DMB();
    ++frame_seq;
#if defined(DISPLAY_SKIP_ADDRESS_CHECK)
    display_test_frame = &shared_frame;
    Cy_IPC_Drv_WriteDataValue(channel, DISPLAY_TEST_PLACEHOLDER_ADDR);
#else
    Cy_IPC_Drv_WriteDataValue(channel, (uint32_t)(uintptr_t)&shared_frame);
#endif
    Cy_IPC_Drv_WriteData1Value(channel, frame_seq);
    (void)Cy_IPC_Drv_LockRelease(channel, 0);
}

#endif  /* CY_CORE_CM7_0 */

#if defined(CY_CORE_CM7_1)

static uint32_t last_seq;

/* 邮箱里的地址必须落在 CM7_0 的 SRAM 里，并且按 32 字节 cache line 对齐。
 * 邮箱被写坏时这里挡一道，免得 CM7_1 拿野指针去 memcpy */
static bool frame_address_ok(uint32_t address)
{
    return (address & 31u) == 0 &&
           address >= DISPLAY_SHARED_SRAM_BASE &&
           address <= DISPLAY_SHARED_SRAM_END - sizeof(DisplayFrame);
}

bool display_fetch(DisplayFrame *out)
{
    volatile stc_IPC_STRUCT_t *channel = display_ipc();
    if (Cy_IPC_Drv_LockAcquire(channel) != CY_IPC_DRV_SUCCESS)
    {
        return false;
    }

    __DMB();
    const uint32_t address = Cy_IPC_Drv_ReadDataValue(channel);
    const uint32_t seq     = Cy_IPC_Drv_ReadData1Value(channel);
    bool received = false;

    if (seq != last_seq && frame_address_ok(address))
    {
#if defined(DISPLAY_SKIP_ADDRESS_CHECK)
        const DisplayFrame *frame = (const DisplayFrame *)display_test_frame;
#else
        const DisplayFrame *frame = (const DisplayFrame *)(uintptr_t)address;
#endif
        SCB_InvalidateDCache_by_Addr((volatile void *)frame, sizeof(*frame));
        memcpy(out, frame, sizeof(*out));
        last_seq = seq;
        received = true;
    }

    __DMB();
    (void)Cy_IPC_Drv_LockRelease(channel, 0);
    return received;
}

#endif  /* CY_CORE_CM7_1 */
