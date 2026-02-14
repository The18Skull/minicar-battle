# RC Racer AI (Minicar Battle 42 Tokyo)

This repository contains an autonomous RC car stack built for **Minicar Battle 42 Tokyo**.  
It combines LiDAR + IMU sensing, data logging, ONNX model training, and onboard inference.

## Features

- Manual control via gamepad (`tools/control.py`)
- Dataset logging:
  - single-stream logger (`tools/drive_logger.py`)
  - parallel logger (`tools/drive_logger_parallel.py`)
- Multi-stream log alignment (`tools/join_logs.py`)
- Model training (`ai/train.py`)
- On-car inference runtime (`ai.py`)
- Offline debugging tools (`ai_debug.py`, `tools/replay_ai.py`)
- Dataset quality report (`tools/dataset_report.py`)

## AI Modes

The training/inference pipeline supports:

- `scan`: current LiDAR scan only
- `prev`: current scan + previous `N` scans (`prev_count`) + IMU
- `join`: current scan + IMU aggregates (`imu_agg`)

Model outputs:

- `out_dim=1`: steer only
- `out_dim=2`: steer + throttle

For steer-only models, throttle is computed by runtime rules in `ai.py` using `config.py`.

## Requirements

Runtime dependencies:

```bash
python -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

Training dependencies:

```bash
source .venv/bin/activate
pip install -r ai/requirements.txt
```

## Hardware

Core hardware used in this project:

- **Raspberry Pi** (Linux, with I2C + serial + gamepad input)
- **PCA9685** PWM driver board (servo + ESC control)
- **LD06 LiDAR** (serial/UART)
- **ICM-20948 IMU** (I2C)
- **RC chassis + ESC + steering servo**

Default assumptions in code/config:

- PCA9685 I2C address: `0x40`
- PCA9685 frequency: `50 Hz`
- LiDAR baud: `230400`
- IMU: `ICM-20948` via `sensors/imu_icm20948.py`

Main wiring-sensitive files:

- `config.py` (channels, signs, pulse widths, offsets)
- `actuators/pca9685.py`
- `sensors/ld06.py`
- `sensors/imu_icm20948.py`

If you change board placement or wiring:

1. re-check steering/ESC direction (`steer_sign`, `esc_forward_sign`)
2. re-check LiDAR angle offset (`angle_offset_deg`)
3. re-check IMU yaw sign (`imu_yaw_sign`)
4. run a short validation log before high-speed tests

## Controller Support

Current control input is based on Linux `evdev` and is tested with DualSense-like controllers.

- Auto-detection looks for device names containing:
  - `wireless controller`
  - `dualsense`
  - `sony`
- Devices containing `touchpad` / `motion sensors` are ignored.
- You can always pass an explicit input device path:

```bash
python -m tools.control /dev/input/event2
python -m tools.drive_logger mylog.jsonl /dev/input/event2
python -m tools.drive_logger_parallel records3/run_01.jsonl /dev/input/event2
```

Axis mapping used by `CarController`:

- `ABS_X` → steering (`-1..1`, deadzone applied)
- `ABS_RZ` (R2) → forward throttle component
- `ABS_Z` (L2) → reverse/brake throttle component
- final throttle = `clamp(R2 - L2, -max_throttle, +max_throttle)`

If left/right steering or forward/reverse are inverted, adjust signs in `config.py`:
- `steer_sign`
- `esc_forward_sign`

## Quick Start

### Sync code to Raspberry Pi

```bash
make sync ADDRESS=10.98.196.76 REMOTE_DIR=/home/pi/final
```

### Controller check

```bash
make devices
make tool-control
```

### Run AI

```bash
python ai.py
python ai.py ai_out_s1
```

## Data Logging

### Option A: single-stream logger

```bash
python -m tools.drive_logger drive_log.jsonl
```

### Option B: parallel logger (recommended)

```bash
python -m tools.drive_logger_parallel records3/session_01.jsonl
```

Output files:

- `records3/session_01.lidar.jsonl`
- `records3/session_01.imu.jsonl`
- `records3/session_01.ctrl.jsonl`

## Join + Train

End-to-end script:

```bash
FEATURE_MODE=join PREV_COUNT=2 ./train_from_records.sh records3
```

`prev` example:

```bash
FEATURE_MODE=prev PREV_COUNT=3 ./train_from_records.sh records3
```

The script performs:

1. per-session join (`tools.join_logs`)
2. merge into `train_join.jsonl`
3. dataset report
4. training of steer-only and dual-output models

## Useful Commands

Through Makefile:

```bash
make tool-drive_logger mylog.jsonl
make tool-drive_logger_parallel records3/run_01.jsonl
make tool-join_logs records3/run_01.lidar.jsonl records3/run_01.imu.jsonl records3/run_01.ctrl.jsonl --out run_01.join.jsonl
make tool-dataset_report train_join.jsonl
make tool-replay_ai train_join.jsonl ai_out_s1
```

Direct calls:

```bash
python -m ai.train train_join.jsonl --out ai_out_prev3 --feature-mode prev --prev-count 3 --out-dim 1 --epochs 30
python ai_debug.py train_join.jsonl ai_out_prev3
python -m tools.replay_ai train_join.jsonl ai_out_prev3
```

## Tuning

Main runtime knobs in `config.py`:

- `throttle_max`
- `throttle_base`
- `throttle_steer_penalty`
- `throttle_curve_exp`
- `throttle_front_penalty`
- `front_trigger_m`
- `front_x_min_m`

Recommended workflow:

1. increase `throttle_max` in small steps (`+0.02`)
2. run 3-5 validation laps after each step
3. if unstable, rollback one step and retrain with new data at that speed

## Troubleshooting

### IMU dropouts

- Current dropout detection is exception-driven in `poll_imu`
- Re-init retry is about every 2 seconds
- Check wiring, power stability, and I2C quality

### Good debug, bad real track behavior

- Verify `feature_mode` consistency
- Run `tools/replay_ai` to compare debug/runtime behavior
- Re-check `config.py` actuator calibration and offsets

### Incomplete sessions

- `train_from_records.sh` skips sessions without full `lidar+imu+ctrl`
- Keep incomplete logs in a separate folder

## Documentation

- `CONFIG.md` — current config parameters
- `AI.md` — current AI pipeline details
