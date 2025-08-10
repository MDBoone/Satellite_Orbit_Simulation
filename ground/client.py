from __future__ import annotations
import socket, threading, time
from typing import Optional, Callable
from satcore.protocol import encode, decode_lines
import config

class GroundClient:
    def __init__(self, on_telem: Optional[Callable[[dict], None]] = None, on_ack: Optional[Callable[[dict], None]] = None):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.on_telem = on_telem
        self.on_ack = on_ack
        self.reader = None
        self.stop = False

    def connect(self):
        self.sock.connect((config.HOST, config.PORT))
        self.reader = threading.Thread(target=self._reader_loop, daemon=True)
        self.reader.start()

    def _reader_loop(self):
        buf = bytearray()
        while not self.stop:
            data = self.sock.recv(4096)
            if not data: break
            buf.extend(data)
            for msg in decode_lines(buf):
                if msg.get("type") == "telemetry" and self.on_telem:
                    self.on_telem(msg["data"])
                elif msg.get("type") == "ack" and self.on_ack:
                    self.on_ack(msg)

    def send_cmd(self, cmd: str, **args):
        self.sock.sendall(encode({"type":"command", "cmd": cmd, "args": args}))

    def close(self):
        self.stop = True
        try: self.sock.close()
        except: pass