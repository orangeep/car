#include "vision_stream.h"
#include "vision_stream_config.h"

#include <string.h>

#if defined(CY_CORE_CM7_1)
#include "zf_device_wifi_spi.h"

#include <stdio.h>

#if WIFI_SPI_AUTO_CONNECT != 0
#error "vision_stream 自己建 TCP 连接，把 zf_device_wifi_spi.h 里的 WIFI_SPI_AUTO_CONNECT 改成 0"
#endif

/* 逐飞这套库的 zf_device_wifi_spi.h 把断开函数声明成 wifi_spi_socket_close，
 * 但 zf_device_wifi_spi.c 里定义的是 wifi_spi_socket_disconnect，按源文件的名字声明 */
uint8 wifi_spi_socket_disconnect(void);
#endif

enum
{
    CRC_OFFSET = 40,
    LINE_RAW_LEFT = 1, LINE_RAW_RIGHT = 2,
    LINE_BIRD_LEFT = 5, LINE_BIRD_RIGHT = 6,
    LINE_WORK_LEFT = 9, LINE_WORK_RIGHT = 10,
    LINE_CENTER = 11, LINE_SEED_LEFT = 12, LINE_SEED_RIGHT = 13
};

static uint32_t crc_table[256];

static void put_u16(uint8_t *out, uint16_t v)
{
    out[0] = (uint8_t)v;
    out[1] = (uint8_t)(v >> 8);
}

static void put_u32(uint8_t *out, uint32_t v)
{
    put_u16(out, (uint16_t)v);
    put_u16(out + 2, (uint16_t)(v >> 16));
}

static void put_f32(uint8_t *out, float v)
{
    uint32_t bits;
    memcpy(&bits, &v, sizeof(bits));
    put_u32(out, bits);
}

static void init_crc(void)
{
    for (uint32_t i = 0; i < 256; ++i)
    {
        uint32_t crc = i;
        for (int bit = 0; bit < 8; ++bit)
        {
            crc = (crc >> 1) ^ ((crc & 1u) ? 0xedb88320u : 0u);
        }
        crc_table[i] = crc;
    }
}

static uint32_t update_crc(uint32_t crc, const uint8_t *data, uint32_t length)
{
    while (length--)
    {
        crc = crc_table[(crc ^ *data++) & 0xffu] ^ (crc >> 8);
    }
    return crc;
}

static uint8_t *start_line(uint8_t *out, int id, int count, uint16_t *groups)
{
    out[0] = (uint8_t)id;
    out[1] = 1;   /* 有符号小端 XY，1/16 像素单位 */
    put_u16(out + 2, (uint16_t)count);
    ++*groups;
    return out + 4;
}

static uint8_t *put_int_line(uint8_t *out, int id, const int32_t pts[][2], int count,
                             int capacity, uint16_t *groups)
{
    if (count > capacity) { count = capacity; }
    if (count <= 0) { return out; }
    out = start_line(out, id, count, groups);
    for (int i = 0; i < count; ++i)
    {
        put_u16(out, (uint16_t)(int16_t)(pts[i][0] * 16));
        put_u16(out + 2, (uint16_t)(int16_t)(pts[i][1] * 16));
        out += 4;
    }
    return out;
}

static uint8_t *put_float_line(uint8_t *out, int id, const float pts[][2], int count,
                               int capacity, uint16_t *groups)
{
    if (count > capacity) { count = capacity; }
    if (count <= 0) { return out; }
    out = start_line(out, id, count, groups);
    for (int i = 0; i < count; ++i)
    {
        const float x = pts[i][0] * 16.0f;
        const float y = pts[i][1] * 16.0f;
        if (x >= -32767.0f && x <= 32767.0f && y >= -32767.0f && y <= 32767.0f)
        {
            put_u16(out, (uint16_t)(int16_t)x);
            put_u16(out + 2, (uint16_t)(int16_t)y);
        }
        else
        {
            put_u16(out, (uint16_t)INT16_MIN);
            put_u16(out + 2, (uint16_t)INT16_MIN);
        }
        out += 4;
    }
    return out;
}

static uint8_t *put_seed(uint8_t *out, int id, bool found, int x, int y, uint16_t *groups)
{
    if (!found) { return out; }
    out = start_line(out, id, 1, groups);
    put_u16(out, (uint16_t)(int16_t)(x * 16));
    put_u16(out + 2, (uint16_t)(int16_t)(y * 16));
    return out + 4;
}

static void put_absent_corner(uint8_t *out)
{
    put_u16(out, (uint16_t)(int16_t)-1);          /* index < 0 表示这个角点不存在 */
    put_u16(out + 2, (uint16_t)(int16_t)INT16_MIN);
    put_f32(out + 4, 0.0f);
    put_f32(out + 8, 0.0f);
}

uint32_t vision_stream_pack(const DisplayFrame *f, uint8_t *out, uint32_t image_bytes,
                            uint32_t send_mfps, uint32_t pack_us, uint32_t spi_us)
{
    static uint32_t frame_id;
    ++frame_id;

    if (image_bytes != 0u)
    {
        memcpy(out + TCVF_HEADER_BYTES, f->gray, image_bytes);
    }

    uint8_t *vision = out + TCVF_HEADER_BYTES + image_bytes;
    memset(vision, 0, TCVF_VISION_BYTES);

    uint16_t flags = 0;
    if (f->projection_ready) { flags |= 1u << 3; }
    /* 位 4 表示车在鸟瞰图里的参考点有效。参考点和预瞄点是一起算出来的，
     * 预瞄点无效时宁可不报参考点，也不要让网页把车画到原点 */
    if (f->aim_ok) { flags |= 1u << 4; }
    if (f->scan_start_y >= 0)
    {
        flags |= (uint16_t)(0x8000u | ((uint16_t)f->scan_start_y << 5));
    }

    put_u16(vision + 0, (uint16_t)(f->effective_bottom_row + 1));
    put_u16(vision + 2, (uint16_t)f->pixel_per_meter);
    put_u16(vision + 4, flags);
    vision[6] = 0;   /* circle_type */
    vision[7] = 0;   /* track_type */
    vision[8] = 0;   /* circle_peak */
    vision[9] = 0;   /* cross_side */
    put_u16(vision + 12, (uint16_t)(int16_t)f->white_x);
    put_u16(vision + 14, (uint16_t)(int16_t)f->white_y);
    put_u16(vision + 16, (uint16_t)(int16_t)f->white_len);
    put_u16(vision + 18, (uint16_t)(int16_t)(f->aim_ok ? f->aim_id : -1));
    put_f32(vision + 20, f->err);
    put_f32(vision + 24, f->aim_distance);
    put_f32(vision + 28, f->car_x);
    put_f32(vision + 32, f->car_y);
    put_f32(vision + 36, f->aim_x);
    put_f32(vision + 40, f->aim_y);

    if (f->projection_ready)
    {
        /* 协议里这一段叫 bird_to_raw：鸟瞰坐标投回相机图像，用的是 bird_mat 的逆 */
        for (int row = 0; row < 3; ++row)
        {
            for (int col = 0; col < 3; ++col)
            {
                put_f32(vision + 44 + 4 * (3 * row + col), f->raw_mat[row][col]);
            }
        }
    }

    put_absent_corner(vision + 80);
    put_absent_corner(vision + 92);
    put_absent_corner(vision + 104);
    put_absent_corner(vision + 116);

    uint16_t groups = 0;
    uint8_t *p = vision + TCVF_VISION_BYTES;
    p = put_int_line(p, LINE_RAW_LEFT, f->left_line, f->left_num, IMG_PTS, &groups);
    p = put_int_line(p, LINE_RAW_RIGHT, f->right_line, f->right_num, IMG_PTS, &groups);
    p = put_float_line(p, LINE_BIRD_LEFT, f->left_bird, f->left_bird_num, IMG_PTS, &groups);
    p = put_float_line(p, LINE_BIRD_RIGHT, f->right_bird, f->right_bird_num, IMG_PTS, &groups);
    p = put_float_line(p, LINE_WORK_LEFT, f->left_filt, f->left_filt_num, IMG_PTS, &groups);
    p = put_float_line(p, LINE_WORK_RIGHT, f->right_filt, f->right_filt_num, IMG_PTS, &groups);
    p = put_float_line(p, LINE_CENTER, f->mid, f->mid_num, RIGHT_OUT_PTS, &groups);
    p = put_seed(p, LINE_SEED_LEFT, f->left_start_found != 0u,
                 f->left_start_x, f->left_start_y, &groups);
    p = put_seed(p, LINE_SEED_RIGHT, f->right_start_found != 0u,
                 f->right_start_x, f->right_start_y, &groups);
    put_u16(vision + 10, groups);

    const uint32_t vision_bytes = (uint32_t)(p - vision);

    memcpy(out, "TCVF", 4);
    out[4] = 1;                                    /* 协议版本 */
    out[5] = image_bytes != 0u ? 1u : 0u;          /* 1 = Gray8，0 = 仅坐标 */
    put_u16(out + 6, (uint16_t)TCVF_HEADER_BYTES);
    put_u32(out + 8, frame_id);
    put_u16(out + 12, (uint16_t)IMAGE_W);
    put_u16(out + 14, (uint16_t)IMAGE_H);
    put_u32(out + 16, image_bytes);
    put_u32(out + 20, vision_bytes);
    put_u32(out + 24, f->process_us);
    put_u32(out + 28, send_mfps);
    put_u32(out + 32, pack_us);
    put_u32(out + 36, spi_us);

    uint32_t crc = update_crc(0xffffffffu, out, CRC_OFFSET);
    crc = update_crc(crc, out + TCVF_HEADER_BYTES, image_bytes + vision_bytes);
    put_u32(out + CRC_OFFSET, crc ^ 0xffffffffu);

    return TCVF_HEADER_BYTES + image_bytes + vision_bytes;
}

void vision_stream_init(void)
{
    init_crc();
#if defined(CY_CORE_CM7_1)
    /* 收发计时全靠 DWT->CYCCNT，开不起来 poll 和 link_dead 会一直读到 0 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xc5acce55u;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
#endif
}

#if defined(CY_CORE_CM7_1)

enum { STREAM_ACK = 0xa5, STREAM_LINES = 0xa6, STREAM_GRAY = 0xa7 };

static char wifi_ssid[]     = VISION_WIFI_SSID;
static char wifi_password[] = VISION_WIFI_PASSWORD;
static char pc_ip[]         = VISION_PC_IP;
static char pc_port[]       = VISION_PC_PORT;

static uint8_t packet[TCVF_MAX_PACKET_BYTES];

static uint32_t last_ack_tick;
static uint32_t last_poll_tick;
static uint32_t image_bytes = IMAGE_H * IMAGE_W;
static uint32_t send_div_counter;

/* 三个统计字段。pack_us 没法把自己算进去，所以报的是上一帧的耗时 */
static uint32_t rate_start_tick;
static uint32_t sent_in_window;
static uint32_t send_mfps;
static uint32_t previous_pack_us;
static uint32_t previous_spi_us;

bool vision_stream_connect(void)
{
    if (!wifi_ssid[0] || !pc_ip[0])
    {
        return false;
    }
    if (wifi_spi_init(wifi_ssid, wifi_password[0] ? wifi_password : NULL) != 0)
    {
        printf("[CM7_1][WiFi] SPI init or network join failed.\r\n");
        return false;
    }
    if (wifi_spi_socket_connect("TCP", pc_ip, pc_port, "0") != 0)
    {
        printf("[CM7_1][WiFi] TCP connect to %s:%s failed.\r\n", pc_ip, pc_port);
        wifi_spi_socket_disconnect();
        return false;
    }
    printf("[CM7_1][WiFi] TCP connected to %s:%s.\r\n", pc_ip, pc_port);

    last_ack_tick = DWT->CYCCNT;
    last_poll_tick = last_ack_tick;
    rate_start_tick = last_ack_tick;
    sent_in_window = 0;
    send_mfps = UINT32_MAX;
    previous_pack_us = UINT32_MAX;
    previous_spi_us = UINT32_MAX;
    image_bytes = IMAGE_H * IMAGE_W;
    send_div_counter = 0;
    return true;
}

void vision_stream_disconnect(void)
{
    wifi_spi_socket_disconnect();
}

void vision_stream_poll(void)
{
    const uint32_t now = DWT->CYCCNT;
    if (now - last_poll_tick < SystemCoreClock / 4u)
    {
        return;
    }
    last_poll_tick = now;

    uint8_t reply[16];
    const uint32_t count = wifi_spi_read_buffer(reply, sizeof(reply));
    for (uint32_t i = 0; i < count; ++i)
    {
        if (reply[i] == STREAM_ACK)
        {
            last_ack_tick = now;
        }
        else if (reply[i] == STREAM_LINES)
        {
            image_bytes = 0u;
        }
        else if (reply[i] == STREAM_GRAY)
        {
            image_bytes = IMAGE_H * IMAGE_W;
        }
    }
}

bool vision_stream_link_dead(void)
{
    return (DWT->CYCCNT - last_ack_tick) >= 4u * SystemCoreClock;
}

bool vision_stream_send(const DisplayFrame *f)
{
    if (send_div_counter++ % STREAM_DIV != 0)
    {
        return true;
    }

    const uint32_t now = DWT->CYCCNT;
    const uint32_t elapsed = now - rate_start_tick;
    if (elapsed >= SystemCoreClock)
    {
        send_mfps = (uint32_t)(1000.0f * (float)sent_in_window * (float)SystemCoreClock
                              / (float)elapsed + 0.5f);
        rate_start_tick = now;
        sent_in_window = 0;
    }

    const uint32_t ticks_per_us = SystemCoreClock / 1000000u;

    const uint32_t pack_start = DWT->CYCCNT;
    const uint32_t length = vision_stream_pack(f, packet, image_bytes,
                                               send_mfps, previous_pack_us, previous_spi_us);
    previous_pack_us = (DWT->CYCCNT - pack_start) / ticks_per_us;

    const uint32_t spi_start = DWT->CYCCNT;
    const uint32_t unsent = wifi_spi_send_buffer(packet, length);
    previous_spi_us = (DWT->CYCCNT - spi_start) / ticks_per_us;
    if (unsent != 0u)
    {
        /* 短传会让这条 TCP 流的字节流错位，只能重连 */
        printf("[CM7_1][WiFi] Send failed, %lu bytes unsent.\r\n", (unsigned long)unsent);
        return false;
    }

    ++sent_in_window;
    return true;
}

#endif  /* CY_CORE_CM7_1 */
