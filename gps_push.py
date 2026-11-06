"""Tiny WebSocket broadcaster for SUMO GPS frames (standard library only)."""

import base64
import binascii
import hashlib
import json
import queue
import struct
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

WEBSOCKET_MAGIC = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"


def text_frame(payload: bytes) -> bytes:
    length = len(payload)
    if length < 126:
        header = bytes((0x81, length))
    elif length < 65536:
        header = bytes((0x81, 126)) + struct.pack("!H", length)
    else:
        header = bytes((0x81, 127)) + struct.pack("!Q", length)
    return header + payload


class GpsBroadcaster:
    def __init__(self):
        self.clients = set()
        self.lock = threading.Lock()

    def publish(self, frame: dict) -> None:
        payload = text_frame(json.dumps(frame, separators=(",", ":")).encode("utf-8"))
        with self.lock:
            clients = tuple(self.clients)
        for client in clients:
            # A slow client gets the newest snapshot; it never blocks SUMO.
            try:
                client.put_nowait(payload)
            except queue.Full:
                try:
                    client.get_nowait()
                except queue.Empty:
                    pass
                client.put_nowait(payload)

    def serve(self, host="127.0.0.1", port=8001) -> None:
        broadcaster = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def do_GET(self):
                key = self.headers.get("Sec-WebSocket-Key", "")
                try:
                    valid_key = len(base64.b64decode(key, validate=True)) == 16
                except (ValueError, binascii.Error):
                    valid_key = False
                if (self.path != "/gps" or
                        self.headers.get("Upgrade", "").lower() != "websocket" or
                        not valid_key):
                    self.send_error(400, "WebSocket endpoint: /gps")
                    return

                accept = base64.b64encode(
                    hashlib.sha1((key + WEBSOCKET_MAGIC).encode("ascii")).digest()
                ).decode("ascii")
                self.send_response(101, "Switching Protocols")
                self.send_header("Upgrade", "websocket")
                self.send_header("Connection", "Upgrade")
                self.send_header("Sec-WebSocket-Accept", accept)
                self.end_headers()

                client = queue.Queue(maxsize=1)
                with broadcaster.lock:
                    broadcaster.clients.add(client)
                try:
                    while True:
                        try:
                            payload = client.get(timeout=10)
                        except queue.Empty:
                            payload = b"\x89\x00"  # WebSocket ping
                        self.wfile.write(payload)
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
                finally:
                    with broadcaster.lock:
                        broadcaster.clients.discard(client)

            def log_message(self, format, *args):
                pass

        server = ThreadingHTTPServer((host, port), Handler)
        server.daemon_threads = True
        print(f"[GPS] WebSocket listening on ws://{host}:{port}/gps", flush=True)
        server.serve_forever()
