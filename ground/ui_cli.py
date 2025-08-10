from __future__ import annotations
import threading, time, json
from .client import GroundClient

def _print_telem(t):
    print("\n--- Telemetry ---")
    print(json.dumps(t, indent=2))
    print("---------------\n> ", end="", flush=True)

def _print_ack(a):
    ok = "OK" if a.get("ok") else "ERR"
    print(f"\n[{ok}] {a.get('note','')}\n> ", end="", flush=True)


def start_cli():
    print("Connecting to satellite...")
    client = GroundClient(_print_telem, _print_ack)
    client.connect()
    print("Connected. Type 'help' for commands.")
    print("> ", end="", flush=True)

    try:
        while True:
            line = input()
            parts = line.strip().split()
            if not parts:
                continue
            cmd = parts[0].lower()
            if cmd == "help":
                print("""
Commands:
  ping
  get_telem
  set_orientation pitch=<deg> yaw=<deg> roll=<deg>
  start_spin rate_dps=<deg/s>
  stop_spin
  quit
""")
            elif cmd == "ping":
                client.send_cmd("ping")
            elif cmd in ("get_telem","telem"):
                client.send_cmd("get_telemetry")
            elif cmd == "set_orientation":
                kwargs = {}
                for kv in parts[1:]:
                    if "=" in kv:
                        k,v = kv.split("=",1)
                        try:
                            kwargs[k] = float(v)
                        except:
                            print(f"Bad value for {k}: {v}")
                client.send_cmd("set_orientation", **kwargs)
            elif cmd == "start_spin":
                rate = 10.0
                for kv in parts[1:]:
                    if kv.startswith("rate_dps="):
                        rate = float(kv.split("=",1)[1])
                client.send_cmd("start_spin", rate_dps=rate)
            elif cmd == "stop_spin":
                client.send_cmd("stop_spin")
            elif cmd in ("quit","exit"):
                break
            else:
                print("Unknown command. Type 'help'.")
            print("> ", end="", flush=True)
    finally:
        client.close()
