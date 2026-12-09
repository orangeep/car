"""Receive the CYT4BB7 TCP client and serve the Pro vision page on the LAN."""

import argparse
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import logging
from pathlib import Path
import socket
from socketserver import BaseRequestHandler, ThreadingTCPServer
import struct
from threading import Condition, Thread
import time
from urllib.parse import urlsplit
import zlib

from protocol import ACK, MODE_COMMANDS, PacketError, UNAVAILABLE, read_frame


ASSETS = Path(__file__).resolve().parent


class LiveFeed:
    def __init__(self):
        self.changed = Condition()
        self.board = None
        self.requested_mode = "gray"
        self.latest = None
        self.revision = 0
        self.received = 0
        self.viewers = 0
        self.started = time.monotonic()
        self.last_frame_at = None
        self.arrivals = deque()

    def attach(self, board):
        with self.changed:
            previous = self.board
            self.board = board
            self.latest = None
            self.arrivals.clear()
            self.changed.notify_all()
        if previous is not None:
            try:
                previous.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass

    def detach(self, board):
        with self.changed:
            if self.board is board:
                self.board = None
                self.latest = None
                self.arrivals.clear()
                self.changed.notify_all()

    def publish(self, board, frame):
        with self.changed:
            if self.board is not board:
                return None
            now = time.monotonic()
            self.latest = frame
            self.revision += 1
            self.received += 1
            self.last_frame_at = now
            self.arrivals.append(now)
            self.trim_rate(now)
            self.changed.notify_all()
            return self.requested_mode

    def trim_rate(self, now):
        while self.arrivals and self.arrivals[0] <= now - 1:
            self.arrivals.popleft()

    def next_frame(self, revision):
        with self.changed:
            self.changed.wait_for(lambda: (self.latest is not None and self.revision != revision)
                                  or (self.board is None and revision != 0), timeout=4)
            if self.revision == revision:
                return revision, None
            return self.revision, self.latest

    def stats(self, http_port):
        with self.changed:
            now = time.monotonic()
            self.trim_rate(now)
            frame = self.latest
            result = {
                "board_connected": self.board is not None,
                "requested_mode": self.requested_mode,
                "stream_mode": frame.mode if frame is not None else None,
                "pc_rx_fps": len(self.arrivals),
                "received": self.received,
                "clients": self.viewers,
                "age_ms": None if self.last_frame_at is None else (now - self.last_frame_at) * 1000,
                "uptime_s": now - self.started,
                "port": http_port,
            }
        if frame is not None:
            result.update(frame_id=frame.frame_id, width=frame.width, height=frame.height,
                          frame_bytes=len(frame.packet), vision_us=frame.process_us,
                          pack_us=frame.pack_us,
                          spi_us=None if frame.spi_us == UNAVAILABLE else frame.spi_us,
                          tx_fps=None if frame.send_mfps == UNAVAILABLE else frame.send_mfps / 1000)
        return result


class BoardHandler(BaseRequestHandler):
    def handle(self):
        board = self.request
        feed = self.server.feed
        board.settimeout(6)
        board.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        attached = False
        sent_mode = None
        next_ack = 0
        try:
            with board.makefile("rb") as reader:
                while True:
                    frame = read_frame(reader)
                    if frame is None:
                        return
                    if not attached:
                        feed.attach(board)
                        attached = True
                    mode = feed.publish(board, frame)
                    if mode is None:
                        return
                    now = time.monotonic()
                    if mode != sent_mode or now >= next_ack:
                        board.sendall(ACK + MODE_COMMANDS[mode])
                        sent_mode = mode
                        next_ack = now + 0.25
        except PacketError as exc:
            logging.warning("Board %s: %s", self.client_address[0], exc)
        except OSError:
            pass
        finally:
            feed.detach(board)


class BoardServer(ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = True


def gray_png(frame):
    def chunk(kind, data):
        body = kind + data
        return struct.pack(">I", len(data)) + body + struct.pack(">I", zlib.crc32(body))

    width, height = frame.width, frame.vision["used_height"]
    pixels = frame.gray
    rows = b"".join(b"\x00" + pixels[y * width:(y + 1) * width].tobytes() for y in range(height))
    info = struct.pack(">IIBBBBB", width, height, 8, 0, 0, 0, 0)
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", info) +
            chunk(b"IDAT", zlib.compress(rows, 1)) + chunk(b"IEND", b""))


class WebHandler(BaseHTTPRequestHandler):
    def log_message(self, format, *args):
        pass

    def do_GET(self):
        path = urlsplit(self.path).path
        feed = self.server.feed
        self.connection.settimeout(2)
        try:
            if path == "/":
                self.send_bytes("text/html; charset=utf-8", (ASSETS / "vision_web.html").read_bytes())
            elif path == "/vision.js":
                self.send_bytes("text/javascript; charset=utf-8", (ASSETS / "vision.js").read_bytes())
            elif path == "/stats":
                data = json.dumps(feed.stats(self.server.server_port), allow_nan=False).encode("utf-8")
                self.send_bytes("application/json; charset=utf-8", data)
            elif path == "/stream":
                self.send_stream(feed)
            elif path == "/snapshot":
                with feed.changed:
                    frame = feed.latest
                if frame is None:
                    self.send_error(503, "Waiting for the board")
                elif frame.image_bytes == 0:
                    self.send_error(409, "No grayscale in lines-only mode")
                else:
                    self.send_bytes("image/png", gray_png(frame))
            else:
                self.send_error(404)
        except OSError:
            pass

    def do_POST(self):
        if urlsplit(self.path).path != "/mode":
            self.send_error(404)
            return
        self.connection.settimeout(2)
        try:
            if self.headers.get_content_type() != "application/json":
                self.send_error(415, "Expected application/json")
                return
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= 128:
                raise ValueError("invalid request length")
            data = self.rfile.read(length)
            if len(data) != length:
                raise ValueError("incomplete mode request")
            message = json.loads(data)
            mode = message.get("mode") if isinstance(message, dict) else None
            if not isinstance(mode, str) or mode not in MODE_COMMANDS:
                raise ValueError("unknown mode")
            with self.server.feed.changed:
                self.server.feed.requested_mode = mode
            self.send_bytes("application/json; charset=utf-8", json.dumps({"mode": mode}).encode("utf-8"))
        except ValueError:
            self.send_error(400, "Invalid stream mode request")
        except OSError:
            pass

    def send_bytes(self, content_type, data):
        self.send_response(200)
        self.send_header("Content-Type", content_type)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def send_stream(self, feed):
        self.connection.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 64 * 1024)
        self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.send_response(200)
        self.send_header("Content-Type", "application/octet-stream")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "close")
        self.end_headers()
        with feed.changed:
            feed.viewers += 1
        try:
            revision = 0
            while True:
                revision, frame = feed.next_frame(revision)
                if frame is None:
                    return
                self.wfile.write(frame.packet)
        finally:
            with feed.changed:
                feed.viewers -= 1


def create_services(host, tcp_port, http_port):
    feed = LiveFeed()
    tcp = BoardServer((host, tcp_port), BoardHandler)
    try:
        web = ThreadingHTTPServer((host, http_port), WebHandler)
    except OSError:
        tcp.server_close()
        raise
    tcp.feed = web.feed = feed
    return tcp, web


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--tcp-port", default=9000, type=int)
    parser.add_argument("--http-port", default=8080, type=int)
    options = parser.parse_args()
    tcp, web = create_services(options.host, options.tcp_port, options.http_port)
    with tcp, web:
        Thread(target=tcp.serve_forever, daemon=True).start()
        print("CYT4BB7 TCP {}:{} | HTTP {}:{}".format(options.host, tcp.server_address[1],
                                                     options.host, web.server_port), flush=True)
        try:
            web.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            tcp.shutdown()


if __name__ == "__main__":
    main()
