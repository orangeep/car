#ifndef PROJECT_DISPLAY_VISION_STREAM_H
#define PROJECT_DISPLAY_VISION_STREAM_H

#include "shared_frame.h"

#include <stdint.h>

#define TCVF_HEADER_BYTES     (44u)
#define TCVF_VISION_BYTES     (128u)
#define TCVF_MAX_PACKET_BYTES (TCVF_HEADER_BYTES + IMAGE_W * IMAGE_H + 4096u)

/* 把一帧快照打成 TCVF v1 包，返回整包字节数。image_bytes 传 0 就是只发边线。
 * send_mfps / pack_us / spi_us 是给网页看的三个统计字段，还没有就传 UINT32_MAX。 */
uint32_t vision_stream_pack(const DisplayFrame *f, uint8_t *out, uint32_t image_bytes,
                            uint32_t send_mfps, uint32_t pack_us, uint32_t spi_us);

/* 初始化 CRC 表和 DWT 时钟 */
void vision_stream_init(void);

/* 阻塞建链，失败返回 false */
bool vision_stream_connect(void);

void vision_stream_disconnect(void);

/* 解析 PC 发回来的 0xa5 / 0xa6 / 0xa7 */
void vision_stream_poll(void);

/* 把一帧发出去。返回 false 表示链路断了要重连 */
bool vision_stream_send(const DisplayFrame *f);

/* 4 秒没收到 PC 的 ACK */
bool vision_stream_link_dead(void);

#endif
