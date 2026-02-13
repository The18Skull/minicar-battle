# AI Driving Overview

This document describes the AI-based driving pipeline used in this repo:
data logging → feature extraction → training → inference on the car → debug UI.
All abbreviations are expanded at least once.

## 1) Data Logging (Ground Truth)

We log one JSON object per line (JSONL). Each line is a single frame.

Typical fields:
- `scan`: LiDAR scan in polar form: `[(angle_deg, dist_m), ...]`
- `steer`: steering command (normalized, -1..1)
- `throttle`: throttle command (normalized)
- `steer_us`, `esc_us`: actuator signals in microseconds
- `t`: timestamp (seconds)
- `imu` (optional): inertial data (yaw rate, accel magnitude)

The tool `tools/drive_logger.py` merges:
- LiDAR data
- gamepad commands
- optional IMU

These logs are the ground truth used for supervised learning.

We also support parallel logging:
- `tools/drive_logger_parallel.py` writes **three** JSONL streams:
  - `*.lidar.jsonl`, `*.imu.jsonl`, `*.ctrl.jsonl`
- `tools/join_logs.py` merges them back into a single `drive_join.jsonl`
  with `imu_agg` and `ctrl_agg` (aggregated windows aligned to each scan).

## 2) Feature Extraction (ai/features.py)

We keep the model small for Raspberry Pi Zero 2 W, so we feed it a compact
vector instead of raw scans.

Steps:
1. **ROI (Region of Interest)**: use only the forward-facing angular window.
2. **Binning**: split ROI into `N` angular bins (e.g., 60).
3. **Distance per bin**: take a representative distance (usually minimum).
4. **Normalize**: z‑score using `x_mean/x_std` from training.

Result: a fixed-size vector `[d0, d1, ..., dN-1]` per frame.

### Feature modes
We support three input modes, selected by `feature_mode` in `stats.json`:

1. **scan**: current scan bins only
2. **prev**: current + previous scan bins + IMU (`yaw_rate`, `accel_mag`)
3. **join**: current scan bins + aggregated IMU + aggregated CTRL

The join mode uses:
- `imu_agg`: mean/min/max of yaw rate and accel magnitude, plus count
- `ctrl_agg`: last/mean steer/throttle, plus count

## 3) Training Target

We support two modes:

**A) Steer‑only model**

- Input: binned scan vector
- Output: `steer` in range `[-1..1]`

Throttle is rule-based (safety and stability):

```
throttle = throttle_base
          - penalty * |steer|^exp
          - front_penalty (if obstacle is close)
clamp(throttle_min, throttle_max)
```

This hybrid approach keeps speed safe and predictable.

**B) Steer+Throttle model**

- Input: binned scan vector
- Output: `[steer, throttle]` in range `[-1..1]`
- Throttle target uses `throttle` (what was sent to ESC).

Both models are trained from the same JSONL; we filter out frames with too
few valid ROI points (`min_points`).

## 4) Model Architecture (ai/train.py)

The model is a small **MLP (Multi‑Layer Perceptron)**. It is a plain stack of
fully-connected layers with fast non-linearities. This keeps inference cheap
while still learning smooth steering.

```
Input:  N bins
Layer1: Linear(N -> 64) + ReLU
Layer2: Linear(64 -> 64) + ReLU
Output: Linear(64 -> out_dim) + tanh
```

Notes:
- **ReLU (Rectified Linear Unit)** is a fast nonlinearity.
- **tanh** keeps output in `[-1..1]` to match steering range.
- Small size keeps inference fast on the Pi.

### Detailed layer math

Let `x` be the input vector of size `N` (bins). Then:

```
h1 = ReLU(W1 * x + b1)   # W1 shape: [64, N]
h2 = ReLU(W2 * h1 + b2)  # W2 shape: [64, 64]
o  = W3 * h2 + b3        # W3 shape: [out_dim, 64]
out = tanh(o)            # out_dim=1 or 2
```

All weights (`W*`) and biases (`b*`) are learned during training.

### Why this size

- 2 hidden layers gives enough capacity for smooth curves
  (a single layer often underfits).
- 64 units is a sweet spot: small enough for Pi Zero,
  large enough to capture left/right wall patterns.
- No convolutions or attention: they are heavier and unnecessary here.

### Output range and stability

We clamp the final output using `tanh`, so the model cannot exceed the allowed
steer range. This helps prevent unsafe spikes even when the input is noisy.

## 5) Loss Function

We use **MSE (Mean Squared Error)**:

```
loss = mean((pred - gt)^2)
```

This is stable and works well for smooth steering signals.

## 6) Outputs (ai_out/)

After training:

- `model.onnx`: model in **ONNX (Open Neural Network eXchange)** format
- `stats.json`: metadata (bins, distance limits, normalizers)
- includes `out_dim` and `min_points`

These are used directly by runtime inference.

## 7) Inference on the Car (ai.py)

Runtime steps:
1. Read LiDAR scan
2. Build features based on `feature_mode`
3. Run ONNX model → `steer` or `[steer, throttle]`
4. If model is steer‑only → compute throttle via rules
5. If model is 2‑output → scale and apply the same safety modifiers:
   - steering penalty
   - front obstacle penalty
   - clamp to `[throttle_min, throttle_max]`
6. Convert to microseconds and send to actuators

Safety:
- Emergency stop if `min_front` is too small
- Timeout if LiDAR data is stale
- Always starts DISARMED (safety-first)

## 8) Debugging (ai_debug.py)

`ai_debug.py` replays JSONL frames and shows:
- scan points
- predicted steering direction
- logged steering/throttle

It supports all feature modes (scan/prev/join) and reads JSONL directly.
The UI uses `ScanViewerBase` (Tkinter), so it stays lightweight and fast.

## 9) Practical Notes

### Dataset Size
More data improves robustness. Variety matters:
- multiple laps
- different speeds
- slightly different lines

### Generalization
The model learns *your* driving style on *this* track.
If the track layout changes (or direction reverses), collect new data.

### Stability
Rule-based throttle keeps speed safe even if steering jitters.
If you later add throttle prediction, keep a safety clamp.

## 10) Abbreviations

- **AI**: Artificial Intelligence
- **ROI**: Region of Interest
- **MLP**: Multi‑Layer Perceptron
- **ReLU**: Rectified Linear Unit
- **MSE**: Mean Squared Error
- **ONNX**: Open Neural Network eXchange
- **UI**: User Interface
- **IMU**: Inertial Measurement Unit
