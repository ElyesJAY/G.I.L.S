"""Lit le flux d'images JPEG envoyé par GStreamer en local (TCP) et le découpe image par image.

GStreamer (`tcpserversink`) envoie les JPEG les uns derrière les autres, sans séparateur.
Un fichier JPEG commence toujours par les octets FF D8 et finit par FF D9 : on s'en sert
pour retrouver les limites de chaque image, puis on la dépose dans le FrameHub.
"""

import socket
import threading
import time

from frame_hub import FrameHub

JPEG_START = b"\xff\xd8"
JPEG_END = b"\xff\xd9"
MAX_BUFFER_BYTES = 8_000_000  # sécurité: si on ne trouve jamais de fin d'image, on repart de zéro


class JpegStreamReader(threading.Thread):
    def __init__(self, source_name: str, port: int, hub: FrameHub):
        super().__init__(daemon=True)
        self.source_name, self.port, self.hub = source_name, port, hub

    def run(self) -> None:
        while True:  # se reconnecte tout seul quand la détection redémarre
            try:
                connection = socket.create_connection(("127.0.0.1", self.port), timeout=1.0)
            except OSError:
                time.sleep(0.4)
                continue
            connection.settimeout(3.0)
            try:
                self._read_frames(connection)
            except OSError:
                pass
            finally:
                connection.close()

    def _read_frames(self, connection: socket.socket) -> None:
        buffer = bytearray()
        while True:
            chunk = connection.recv(262144)
            if not chunk:
                return
            buffer += chunk
            while True:
                start = buffer.find(JPEG_START)
                if start < 0:
                    buffer.clear()
                    break
                end = buffer.find(JPEG_END, start + 2)
                if end < 0:  # image incomplète: on attend la suite
                    if start > 0:
                        del buffer[:start]
                    if len(buffer) > MAX_BUFFER_BYTES:
                        buffer.clear()
                    break
                self.hub.publish(self.source_name, bytes(buffer[start : end + 2]))
                del buffer[: end + 2]
