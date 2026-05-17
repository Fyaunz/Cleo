# Cleo — A Human-Robot-Interaction Demonstrator

A small SDK and Raspberry Pi daemon for controlling a 3‑DOF differential robot head (pan + two motors for pitch/roll) with low-level hardware support and higher-level trajectory generation (Ruckig). The repository contains an SDK for remote clients, a Pi-side controller/daemon, networking helpers (ZMQ), and demo scripts.

## Key features

- Remote SDK (`cleosdk`) with `RobotHead` client for commanding a Pi-hosted robot.
- Pi daemon (`pi_controller`) that drives servos, publishes telemetry and video, and listens for commands.
- Smooth trajectory generation with `ruckig` (OTG) and time-based hardware profiles.
- Example/demo scripts for common workflows (movement profiles, video streaming, matrix‑based poses).

## Requirements

- Python >= 3.13 (declared in `pyproject.toml`)
- System packages / device drivers for your servos (e.g. USB serial adapters)
- Recommended Python packages are declared in `pyproject.toml` (`pyzmq`, `dynamixel-sdk`, `ruckig`, `numpy`, `scipy`, `opencv-python`, `pydantic`, `matplotlib`).

## Repository layout

- `cleosdk/` — SDK and demo clients (`cleo.py`, `demo_move.py`, `demo_track.py`, `demo_video.py`, `demo/`)
- `pi_controller/` — Raspberry Pi daemon and HAL (`main.py`, `hal/`)
- `network/` — ZMQ helpers: `command.py`, `telemetry.py`, `video.py`, `router.py`
- `tools/` — plotting and utility scripts
- `pyproject.toml` — project metadata and dependencies

## Installation (development)

This project uses `devenv` for reproducible development environments (see `devenv.yaml` / `devenv.nix`). Prefer the `devenv` workflow below; a simple `venv` fallback is provided.

1. Install `devenv` (recommended).

2. Create and enter the project environment (one of the two options):

- Start an interactive shell with the configured environment:

```bash
devenv shell
# now you are in the environment
```

- Or run a single command inside the environment without spawning a shell:

```bash
devenv run python -m pip install -e .
```

3. From within the `devenv` shell, install the project in editable mode so demos can import modules:

```bash
python -m pip install -e .
```

Fallback: if you don't want to use `devenv`, create a regular virtual environment and install the package:

```bash
python -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -e .
```

Note: The project uses `hatchling` as the build backend (see `pyproject.toml`). Use your preferred tooling if you have an alternative workflow.

## Quick start — SDK demos (local or remote Pi)

- Run a demo client that exercises the head (from the project root):

```bash
# Recommended: after installing the package
python -m cleosdk.demo_move

# Or run the demo script directly (ensure PYTHONPATH includes project root)
python cleosdk/demo_move.py
```

- By default the SDK connects to `localhost` on the ports used by the Pi daemon. To target a remote Pi, pass its IP to `RobotHead(ip="<PI_IP>")` in the demo or set the `ip` argument.

## Quick start — Pi daemon

1. On the Raspberry Pi (or the device connected to servos), install the same requirements.
2. Edit `pi_controller/main.py` and set `device_name` and `servo_ids` to match your hardware.
3. Run the daemon:

```bash
python -m pi_controller.main
```

The daemon exposes ZMQ endpoints (defaults in code):

- Commands (REQ/REP): port 5555
- Telemetry (PUB/SUB): port 5556
- Video (PUB/SUB): port 5557

## License

Add your preferred license here (e.g. MIT, Apache-2.0) or include a `LICENSE` file at the repository root.

---
