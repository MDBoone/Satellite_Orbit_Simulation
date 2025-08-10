import json
from typing import Any, Dict

# Simple JSON-line protocol per message

def encode(msg: Dict[str, Any]) -> bytes:
    return (json.dumps(msg) + "\n").encode("utf-8")


def decode_lines(buffer: bytearray):
    # Yield full JSON objects split by '\n'
    while True:
        try:
            idx = buffer.index(ord('\n'))
        except ValueError:
            return
        line = buffer[:idx].decode("utf-8"); del buffer[:idx+1]
        if line.strip():
            yield json.loads(line)
