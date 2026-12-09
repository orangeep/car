#ifndef PROJECT_DISPLAY_VISION_STREAM_CONFIG_H
#define PROJECT_DISPLAY_VISION_STREAM_CONFIG_H

/* 填你自己的 WiFi 和电脑 IP。留空则 CM7_1 不启动图传。 */
#define VISION_WIFI_SSID      "Xiaomi 15"
#define VISION_WIFI_PASSWORD  "12345678"
#define VISION_PC_IP          "10.28.149.177"
#define VISION_PC_PORT        "9000"

/* 每几帧发一次图传。IPS 渲染和 WiFi 发送抢时间，超时就调大。 */
#define STREAM_DIV            (1)

#endif
