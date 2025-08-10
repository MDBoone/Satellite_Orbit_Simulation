from __future__ import annotations
import socket, threading, time, logging, math
from dataclasses import dataclass, asdict
from typing import Optional

from .physics import State2D, step_rk4, circular_orbit_state, R_EARTH
from satcore.pid import PID
from .protocol import encode, decode_lines
from .utils import Rate, clamp
import config

@dataclass
class Attitude:
    pitch: float = 0.0  # deg
    yaw: float = 0.0    # deg
    roll: float = 0.0   # deg
    dpitch: float = 0.0 # deg/s
    dyaw: float = 0.0
    droll: float = 0.0

@dataclass
class Telemetry:
    timestamp: float
    pos_m: tuple
    vel_mps: tuple
    alt_m: float
    attitude_deg: tuple
    rates_dps: tuple
    battery_pct: float
    mode: str

class SatelliteServer:
    def __init__(self):
        self.log = logging.getLogger("satellite")
        self.dt = config.SIM_DT
        # Orbit init: 500 km circular
        self.state = circular_orbit_state(altitude_m=500e3)
        # Attitude control
        self.att = Attitude()
        self.target_att = Attitude()  # target pitch/yaw/roll
        self.pid_pitch = PID(1.0, 0.1, 0.2)
        self.pid_yaw   = PID(1.0, 0.1, 0.2)
        self.pid_roll  = PID(1.0, 0.1, 0.2)
        self.torque_limit = 5.0  # deg/s^2 (simulated actuator capability)
        # Power
        self.battery = 100.0
        self.mode = "IDLE"  # IDLE, SLEWING, SPIN
        self.spin_rate = 0.0  # deg/s roll
        # Networking
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.client: Optional[socket.socket] = None
        self.reader_thread: Optional[threading.Thread] = None
        self.stop_event = threading.Event()

    def start(self):
        logging.basicConfig(level=getattr(logging, config.LOG_LEVEL))
        self.log.info("Starting Satellite Server on %s:%d", config.HOST, config.PORT)
        self.sock.bind((config.HOST, config.PORT))
        self.sock.listen(1)
        threading.Thread(target=self._accept_loop, daemon=True).start()
        # Simulation main loop
        try:
            while not self.stop_event.is_set():
                t0 = time.perf_counter()
                self._step_sim()
                # telemetry push at TELEM_RATE_HZ
                if self.client and (int(t0 * config.TELEM_RATE_HZ) != int(time.perf_counter() * config.TELEM_RATE_HZ)):
                    self._send_telem()
                time.sleep(self.dt)
        finally:
            self.shutdown()

    def _accept_loop(self):
        while not self.stop_event.is_set():
            c, addr = self.sock.accept()
            self.log.info("Client connected from %s", addr)
            # Replace existing client if present
            if self.client:
                try: self.client.close()
                except: pass
            self.client = c
            self.reader_thread = threading.Thread(target=self._client_reader, args=(c,), daemon=True)
            self.reader_thread.start()

    def _client_reader(self, c: socket.socket):
        buf = bytearray()
        try:
            while not self.stop_event.is_set():
                data = c.recv(4096)
                if not data:
                    break
                buf.extend(data)
                for msg in decode_lines(buf):
                    self._handle_msg(msg)
        except Exception as e:
            self.log.warning("Client read error: %s", e)
        finally:
            try: c.close()
            except: pass
            if self.client == c:
                self.client = None
            self.log.info("Client disconnected")

    # ===== Simulation core =====
    def _step_sim(self):
        # Orbit
        self.state = step_rk4(self.state, self.dt)
        # Attitude control
        if self.mode == "SPIN":
            self.att.roll += self.spin_rate * self.dt
        # PID toward target
        torq_p = clamp(self.pid_pitch.update(self.target_att.pitch, self.att.pitch, self.dt), -self.torque_limit, self.torque_limit)
        torq_y = clamp(self.pid_yaw.update(self.target_att.yaw,   self.att.yaw,   self.dt), -self.torque_limit, self.torque_limit)
        torq_r = clamp(self.pid_roll.update(self.target_att.roll,  self.att.roll,  self.dt), -self.torque_limit, self.torque_limit)
        # integrate angular rates and angles
        self.att.dpitch += torq_p * self.dt
        self.att.dyaw   += torq_y * self.dt
        self.att.droll  += torq_r * self.dt
        self.att.pitch  += self.att.dpitch * self.dt
        self.att.yaw    += self.att.dyaw   * self.dt
        self.att.roll   += self.att.droll  * self.dt
        # Power usage: base + control activity
        act = abs(torq_p) + abs(torq_y) + abs(torq_r) + abs(self.spin_rate)*0.1
        self.battery = max(0.0, self.battery - (0.005 + 0.0005*act))

    def _send_telem(self):
        if not self.client: return
        x,y,vx,vy = self.state.as_tuple()
        alt = math.hypot(x, y) - R_EARTH
        msg = {
            "type":"telemetry",
            "data": asdict(Telemetry(
                timestamp=time.time(),
                pos_m=(x,y),
                vel_mps=(vx,vy),
                alt_m=alt,
                attitude_deg=(self.att.pitch, self.att.yaw, self.att.roll),
                rates_dps=(self.att.dpitch, self.att.dyaw, self.att.droll),
                battery_pct=self.battery,
                mode=self.mode,
            ))
        }
        try:
            self.client.sendall(encode(msg))
        except Exception as e:
            self.log.debug("Send telem failed: %s", e)

    # ===== Command handling =====
    def _handle_msg(self, msg):
        t = msg.get("type")
        if t != "command":
            return
        cmd = msg.get("cmd")
        args = msg.get("args", {})
        self.log.info("CMD %s %s", cmd, args)
        if cmd == "set_orientation":
            self.target_att.pitch = float(args.get("pitch", self.target_att.pitch))
            self.target_att.yaw   = float(args.get("yaw",   self.target_att.yaw))
            self.target_att.roll  = float(args.get("roll",  self.target_att.roll))
            self.mode = "SLEWING"
            self._ack(ok=True, note="Target updated")
        elif cmd == "start_spin":
            self.spin_rate = float(args.get("rate_dps", 10.0))
            self.mode = "SPIN"
            self._ack(ok=True, note=f"Spin {self.spin_rate} dps")
        elif cmd == "stop_spin":
            self.spin_rate = 0.0
            self.mode = "IDLE"
            self._ack(ok=True, note="Spin stopped")
        elif cmd == "get_telemetry":
            self._send_telem()
        elif cmd == "ping":
            self._ack(ok=True, note="pong")
        else:
            self._ack(ok=False, note=f"Unknown command: {cmd}")

    def _ack(self, ok: bool, note: str = ""):
        if not self.client: return
        try:
            self.client.sendall(encode({"type":"ack", "ok": ok, "note": note}))
        except: pass

    def shutdown(self):
        self.stop_event.set()
        try: self.sock.close()
        except: pass
        try: self.client and self.client.close()
        except: pass
