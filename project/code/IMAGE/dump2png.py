# -*- coding: utf-8 -*-
"""
把串口 dump 出来的灰度帧（每行 376 个十六进制字符）转成 PNG，方便在画图里读像素坐标。
只用 Python 标准库。

用法:
    python dump2png.py dump.txt frame.png

dump.txt 里只要有一行 >= 300 个十六进制字符，就当作一行图像 (188 像素 = 376 字符)。
带 FRAME_BEGIN / FRAME_END 标记、串口时间戳、CR/LF 都能容忍。
"""
import re
import struct
import sys
import zlib
from pathlib import Path

W, H = 188, 120
LINE_PX = W * 2          # 每行 376 个十六进制字符
HEX_RUN = re.compile(r"[0-9A-Fa-f]{%d,}" % (LINE_PX - 60))


def read_text_any(path):
    data = Path(path).read_bytes()
    for encoding in ("utf-8-sig", "gbk", "utf-16"):
        try:
            return data.decode(encoding)
        except UnicodeDecodeError:
            continue
    return data.decode("utf-8", errors="replace")


def parse(path):
    rows = []
    for line in read_text_any(path).splitlines():
        match = HEX_RUN.search(line.strip())
        if not match:
            continue
        run = match.group(0)
        if len(run) < LINE_PX:
            continue
        try:
            rows.append(bytes.fromhex(run[:LINE_PX]))
        except ValueError:
            continue
    return rows


def write_png(path, rows):
    raw = b"".join(b"\x00" + bytes(row) for row in rows)

    def chunk(tag, data):
        return (struct.pack(">I", len(data)) + tag + data +
                struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF))

    ihdr = struct.pack(">IIBBBBB", W, len(rows), 8, 0, 0, 0, 0)
    png = (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) +
           chunk(b"IDAT", zlib.compress(raw, 9)) + chunk(b"IEND", b""))
    Path(path).write_bytes(png)


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        return 1

    src = Path(sys.argv[1])
    dst = Path(sys.argv[2])
    if not src.exists():
        print("找不到 %s" % src)
        return 1

    rows = parse(src)
    if not rows:
        print("没解析到图像行。检查: 每行是否 >= %d 个十六进制字符, 是否被串口助手加了换行" % LINE_PX)
        return 1
    if len(rows) != H:
        print("警告: 解析到 %d 行, 期望 %d 行; 先按实际行数输出" % (len(rows), H))
    rows = rows[:H]

    values = [v for row in rows for v in row]
    write_png(dst, rows)
    print("%s -> %s  (%dx%d)" % (src.name, dst, W, len(rows)))
    print("灰度范围 %d..%d, 均值 %.1f（太暗或全白说明曝光/阈值该调了）"
          % (min(values), max(values), sum(values) / float(len(values))))
    print("下一步: 用画图打开, 放大 800%, 鼠标移到交点, 状态栏读 (u, v) —— 不用再减 26")
    return 0


if __name__ == "__main__":
    sys.exit(main())
