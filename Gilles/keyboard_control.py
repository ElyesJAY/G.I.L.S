#!/usr/bin/env python3

import argparse
import json
import os
import re
import sys
import termios
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Lock
from time import monotonic


DEFAULT_PORT = "/dev/cu.usbserial-0001"
POSITION_LIMIT = (1 << 20) - 1  # Positions travel as 21-bit two's complement.
HTTP_PORT = 8765
CONTROL_PAGE = Path(__file__).with_name("keyboard_control.html")


def open_serial(port):
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        settings = termios.tcgetattr(fd)
        settings[0] = 0
        settings[1] = 0
        settings[2] = termios.CLOCAL | termios.CREAD | termios.CS8
        settings[3] = 0
        settings[4] = settings[5] = termios.B115200
        settings[6][termios.VMIN] = 1
        settings[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, settings)
    except (OSError, termios.error):
        os.close(fd)
        raise
    return fd


def send_key_state(fd, state, delay_us=None):
    if delay_us is None:
        frame = bytes((0xFF, 0xA0 | state))
    else:
        # Two seven-bit bytes encode the delay and leave 0xFF as the frame marker.
        frame = bytes((0xFF, 0xB0 | state, delay_us >> 7, delay_us & 0x7F))
    try:
        os.write(fd, frame)
    except BlockingIOError:
        pass  # The next heartbeat sends the latest state again.


def encode_position(value):
    value &= (1 << 21) - 1
    return bytes(((value >> 14) & 0x7F, (value >> 7) & 0x7F, value & 0x7F))


def send_goto(fd, targets, delay_us):
    frame = bytes((0xFF, 0xD0)) + b"".join(map(encode_position, targets))
    frame += bytes((delay_us >> 7, delay_us & 0x7F))
    try:
        os.write(fd, frame)
    except BlockingIOError:
        pass  # The next heartbeat sends the target again.


class ControlHandler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path == "/position":
            try:
                payload = json.dumps(self.server.read_positions()).encode("ascii")
            except OSError:
                self.send_error(503, "Serial port unavailable")
                return
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(payload)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(payload)
            return

        if self.path != "/":
            self.send_error(404)
            return

        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(self.server.page)))
        self.send_header("Content-Security-Policy", "frame-ancestors 'none'")
        self.end_headers()
        self.wfile.write(self.server.page)

    def do_POST(self):
        if self.headers.get("Origin") not in self.server.allowed_origins:
            self.send_error(403)
            return

        goto = re.fullmatch(r"/goto/(-?[0-9]{1,7})/(-?[0-9]{1,7})/([0-9]{1,5})", self.path)
        command = re.fullmatch(r"/keys/([0-9a-f])(?:/([0-9]{1,5}))?", self.path)
        if goto is None and command is None:
            self.send_error(404)
            return
        delay = (goto or command).groups()[-1]
        delay_us = int(delay) if delay is not None else None
        if delay_us is not None and not 100 <= delay_us <= 10000:
            self.send_error(400)
            return

        try:
            if goto is not None:
                # Targets are in motor order: vertical (25 / 26), then horizontal (27 / 14).
                targets = tuple(map(int, goto.groups()[:2]))
                if any(abs(target) > POSITION_LIMIT for target in targets):
                    self.send_error(400)
                    return
                send_goto(self.server.serial_fd, targets, delay_us)
            else:
                send_key_state(self.server.serial_fd, int(command.group(1), 16), delay_us)
        except OSError:
            self.send_error(503, "Serial port unavailable")
            return

        self.send_response(204)
        self.end_headers()

    def log_message(self, _format, *_args):
        pass


class ControlServer(ThreadingHTTPServer):
    def __init__(self, serial_fd):
        self.page = CONTROL_PAGE.read_bytes()
        self.serial_fd = serial_fd
        self.position_lock = Lock()
        self.position_buffer = b""
        self.positions = None
        self.last_position_at = 0
        super().__init__(("127.0.0.1", HTTP_PORT), ControlHandler)
        self.origin = f"http://127.0.0.1:{self.server_port}"
        self.allowed_origins = {self.origin, f"http://localhost:{self.server_port}"}

    def read_positions(self):
        with self.position_lock:
            try:
                received = os.read(self.serial_fd, 4096)
            except BlockingIOError:
                received = b""

            *lines, remaining = (self.position_buffer + received).split(b"\n")
            self.position_buffer = remaining[-48:]
            for line in reversed(lines):
                match = re.fullmatch(rb"P (-?[0-9]{1,19}) (-?[0-9]{1,19})", line)
                if match is not None:
                    self.positions = tuple(map(int, match.groups()))
                    self.last_position_at = monotonic()
                    break
            return self.positions if monotonic() - self.last_position_at < 1 else None


def main():
    parser = argparse.ArgumentParser(description="Piloter les moteurs avec les flèches du Mac.")
    parser.add_argument("port", nargs="?", default=DEFAULT_PORT, help="Port série de l’ESP32")
    port = parser.parse_args().port

    try:
        fd = open_serial(port)
        try:
            with ControlServer(fd) as server:
                termios.tcflush(fd, termios.TCIFLUSH)
                if os.write(fd, b"\xff\xc0") != 2:
                    raise OSError("Remise à zéro du compteur incomplète")
                print(f"---> {server.origin}", flush=True)
                server.serve_forever()
        finally:
            try:
                send_key_state(fd, 0)
            except OSError:
                pass
            os.close(fd)
    except KeyboardInterrupt:
        return 0
    except (OSError, termios.error) as error:
        print(f"Impossible de démarrer la commande ({error})", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
