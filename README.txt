# Satellite Orbit Simulation & Control (Python)

## Quick Start
1) (Optional) Create venv and install matplotlib if you want plots later
```bash
python -m venv .venv && . .venv/bin/activate  # Windows: .venv\\Scripts\\activate
pip install -r requirements.txt
```

2) Start the satellite (server) in Terminal A:
```bash
python run_satellite.py
```

3) Start the ground station (client CLI) in Terminal B:
```bash
python run_ground.py
```

## CLI Examples
```
ping
get_telem
set_orientation pitch=10 yaw=5 roll=0
start_spin rate_dps=15
stop_spin
quit
```

## Notes
- Orbit model is a 2D two‑body RK4 for clarity.
- Attitude control uses three independent PID loops (deg domain) with torque and power constraints.
- Telemetry is streamed at 2 Hz and also available on-demand via `get_telem`.
- Protocol is JSON-over-TCP with one message per line. Safe to extend.

## Extensions (next steps)
- Add Tkinter dashboard for live plots of altitude and attitude.
- Add sunlight/eclipse power model and battery charging.
- Add UDP beacons for broadcast telemetry.
- Replace 2D orbit with full 3D Keplerian prop and ECI→ECEF conversion.
- Persist logs to CSV for analysis.
