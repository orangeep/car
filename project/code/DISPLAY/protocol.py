"""CYT4BB7 vision packet with optional grayscale, version 1."""

from dataclasses import dataclass
import math
import struct
import zlib


HEADER = struct.Struct("<4sBBHIHHIIIIIII")
VISION_BYTES = 128
MAX_IMAGE_BYTES = 2 * 1024 * 1024
MAX_VISION_BYTES = 64 * 1024
ACK = b"\xa5"
MODE_COMMANDS = {"lines": b"\xa6", "gray": b"\xa7"}
UNAVAILABLE = 0xffffffff


class PacketError(ValueError):
    pass


@dataclass(frozen=True)
class Frame:
    packet: bytes
    frame_id: int
    width: int
    height: int
    image_bytes: int
    process_us: int
    send_mfps: int
    pack_us: int
    spi_us: int
    vision: dict
    lines: dict

    @property
    def gray(self):
        return memoryview(self.packet)[HEADER.size:HEADER.size + self.image_bytes]

    @property
    def mode(self):
        return "gray" if self.image_bytes else "lines"


def read_frame(reader):
    header = reader.read(HEADER.size)
    if not header:
        return None
    if len(header) != HEADER.size:
        raise PacketError("incomplete header")
    (magic, version, pixel_format, size, frame_id, width, height, image_size, vision_size,
     process_us, send_mfps, pack_us, spi_us, checksum) = HEADER.unpack(header)
    if (magic, version, size) != (b"TCVF", 1, HEADER.size) or pixel_format not in (0, 1):
        raise PacketError("unsupported frame header")
    pixels = width * height
    if (not 0 < pixels <= MAX_IMAGE_BYTES or image_size != (pixels if pixel_format == 1 else 0) or
            not VISION_BYTES <= vision_size <= MAX_VISION_BYTES):
        raise PacketError("invalid frame lengths")

    payload = reader.read(image_size + vision_size)
    if len(payload) != image_size + vision_size:
        raise PacketError("incomplete payload")
    if zlib.crc32(payload, zlib.crc32(header[:-4])) != checksum:
        raise PacketError("CRC mismatch")
    vision, lines = decode_vision(memoryview(payload)[image_size:], height)
    return Frame(header + payload, frame_id, width, height, image_size,
                 process_us, send_mfps, pack_us, spi_us, vision, lines)


def decode_vision(data, height):
    used_height, pixels_per_meter, flags, circle, track, peak, cross, count = struct.unpack_from(
        "<3H4BH", data)
    if not 1 <= used_height <= height:
        raise PacketError("invalid effective height")
    # Bits 5-14 contain the scan start row when bit 15 is set.
    scan_start_y = (flags >> 5) & 0x3ff if flags & 0x8000 else None
    if scan_start_y is not None and scan_start_y >= used_height:
        raise PacketError("invalid scan start row")
    white_x, white_y, white_len, aim_id = struct.unpack_from("<4h", data, 12)
    error, aim_distance, car_x, car_y, aim_x, aim_y = struct.unpack_from("<6f", data, 20)
    matrix = struct.unpack_from("<9f", data, 44) if flags & 8 else None
    if (not all(map(math.isfinite, (error, aim_distance, car_x, car_y, aim_x, aim_y))) or
            (matrix is not None and not all(map(math.isfinite, matrix)))):
        raise PacketError("non-finite vision values")

    corners = {}
    for offset, key in zip(range(80, 128, 12), ("left", "right", "far_left", "far_right")):
        index, degrees, x, y = struct.unpack_from("<hhff", data, offset)
        if index < 0:
            corners[key] = None
        elif math.isfinite(x) and math.isfinite(y):
            corners[key] = {"id": index, "x": x, "y": y,
                            "deg": None if degrees == -32768 else degrees / 100}
        else:
            raise PacketError("non-finite corner")

    lines = {}
    offset = VISION_BYTES
    for _ in range(count):
        if offset + 4 > len(data):
            raise PacketError("incomplete line header")
        line_id, encoding, points = struct.unpack_from("<BBH", data, offset)
        offset += 4
        end = offset + 4 * points
        if line_id in lines or end > len(data) or encoding != 1:
            raise PacketError("invalid line group")
        lines[line_id] = tuple(struct.iter_unpack("<hh", data[offset:end]))
        offset = end
    if offset != len(data):
        raise PacketError("unexpected vision data")

    vision = {
        "used_height": used_height, "pixels_per_meter": pixels_per_meter,
        "straight_left": bool(flags & 1), "straight_right": bool(flags & 2),
        "circle": circle, "track": track, "white_peak": peak,
        "cross": cross, "cross_patch": bool(flags & 4),
        "white": (white_x, white_y, white_len), "scan_start_y": scan_start_y, "corners": corners,
        "error_deg": error, "aim_distance_m": aim_distance,
        "car": (car_x, car_y) if flags & 16 else None,
        "aim": (aim_x, aim_y) if aim_id >= 0 else None, "aim_id": aim_id,
        "bird_to_raw": matrix,
    }
    return vision, lines
