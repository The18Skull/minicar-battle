# AI Pipeline

## 1) Logging and Dataset

Two data collection options:

- `tools/drive_logger.py`: single JSONL stream (`scan`, `steer`, `throttle`, optional `imu`)
- `tools/drive_logger_parallel.py`: three independent streams:
  - `*.lidar.jsonl`
  - `*.imu.jsonl`
  - `*.ctrl.jsonl`

Parallel logs are aligned with:

- `tools/join_logs.py` → `drive_join.jsonl` containing:
  - `scan`
  - `imu_agg`
  - `ctrl_agg`
  - target labels `steer`, `throttle` (via `--ctrl-target`, usually `median`)

`train_from_records.sh` automates join + train.

## 2) Feature Modes

`ai.train` supports `--feature-mode auto|scan|prev|join`.

- `scan`:
  - current scan bins only

- `prev`:
  - current scan + previous `N` scans (`--prev-count`)
  - plus IMU (`yaw_rate`, `accel_mag`)

- `join`:
  - current scan + `imu_agg`
  - `ctrl_agg` is intentionally **not used** as model input (removed to avoid unstable feedback behavior)

## 3) Model

File: `ai/train.py`

MLP architecture:

- `Linear(input_dim -> 64) + ReLU`
- `Linear(64 -> 32) + ReLU`
- `Linear(32 -> out_dim) + Tanh`

Output modes:

- `out_dim=1`: steer-only
- `out_dim=2`: steer + throttle

Loss:

- `MSE` (Mean Squared Error)

Saved artifacts:

- `model.onnx`
- `stats.json` (`feature_mode`, `prev_count`, normalization stats, etc.)

## 4) Runtime Inference (`ai.py`)

Run:

- `python ai.py` (uses `ai_out`)
- `python ai.py <model_dir>`

Runtime flow:

1. read LiDAR scan
2. assemble features based on `feature_mode` from `stats.json`
3. run ONNX inference
4. apply throttle/safety modifiers
5. send commands to actuators

Safety:

- stale/empty scan (`lidar_timeout_s`) → safe stop (`steer=0`, `throttle=0`)
- emergency stop by `emergency_front_m`

## 5) Validation and Debug

- `ai_debug.py`: visual replay + prediction overlay
- `tools/replay_ai.py`: numeric debug-vs-runtime consistency check

For joined logs:

- `replay_ai` uses `imu_agg` when available.

## 6) Training Script

`train_from_records.sh` supports:

- `FEATURE_MODE=auto|scan|prev|join`
- `PREV_COUNT=<N>`
- `WINDOW`, `CTRL_LAG`, `EPOCHS`, `OUT_STEER`, `OUT_DUAL`, etc.

Example:

```bash
FEATURE_MODE=prev PREV_COUNT=3 ./train_from_records.sh records3
```

## 7) Practical Notes

- Current `join` stability relies on removing `ctrl_agg` from model input.
- For high-speed snake sections:
  - increase `prev_count`
  - collect more data at target speed
  - tune throttle penalties in `config.py`

## Abbreviations

- AI: Artificial Intelligence
- ROI: Region of Interest
- IMU: Inertial Measurement Unit
- MLP: Multi-Layer Perceptron
- ONNX: Open Neural Network Exchange
- MSE: Mean Squared Error
