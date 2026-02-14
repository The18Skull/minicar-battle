# Config Reference

Source of truth: `config.py`

This document only covers parameters that are currently used.

## LiDAR

- `lidar_port`, `lidar_baud`: LD06 serial port and baudrate
- `lidar_span_deg`: angular span requested per `read_scan` call
- `angle_offset_deg`: LiDAR-to-car heading offset

## IMU

- `imu_yaw_sign`: yaw sign correction (`1` or `-1`)
- `imu_gyro_units`: `"auto" | "rad/s" | "deg/s"`

Note: runtime IMU dropout handling is currently exception-based, not `imu_timeout_s`-based.

## PCA9685 / Actuators

- `pca9685_address`, `pca9685_freq_hz`
- `esc_channel`, `servo_channel`
- `servo_center_us`, `servo_left_us`, `servo_right_us`, `steer_sign`
- `esc_neutral_us`, `esc_min_us`, `esc_max_us`, `esc_forward_sign`, `esc_neutral_pulse_s`

## Loops

- `control_hz`: main control loop frequency
- `telemetry_hz`: telemetry/UI frequency

## Geometry and ROI

- `left_sector_deg`, `right_sector_deg`, `front_sector_deg`
- `dist_min_m`, `dist_max_m`
- `front_min_points`, `front_percentile`, `front_x_min_m`

`front_x_min_m` controls how strictly points are considered "in front".

## Front safety / behavior

- `emergency_front_m`: hard stop threshold
- `front_trigger_m`: threshold for front-based throttle penalty
- `front_turn_steer`: helper coefficient for front-turn logic (if used by a specific mode)
- `lidar_timeout_s`: stale LiDAR timeout used by `ai.py`
- `imu_timeout_s`: currently not used directly in runtime logic

## Throttle shaping

- `throttle_base`
- `throttle_min`
- `throttle_max`
- `throttle_steer_penalty`
- `throttle_curve_exp`
- `throttle_front_penalty`

Runtime formula in `ai.py`:

- steer penalty: `- throttle_steer_penalty * abs(steer) ** throttle_curve_exp`
- front penalty: `- throttle_front_penalty * factor(front_trigger_m, min_front)`
- then clamp to `[throttle_min, throttle_max]`

## UI / map

- `downsample_points`: LiDAR downsampling for visualization

## Quick tuning guide

If the car slips/fails on snake sections:

1. increase `throttle_steer_penalty` by `+0.02..0.05`
2. optionally increase `throttle_curve_exp` by `+0.1..0.3`
3. optionally increase `throttle_front_penalty` by `+0.02..0.05`

If the car is too slow:

1. increase `throttle_max` by `+0.02`
2. optionally increase `throttle_base` by `+0.01`
3. validate stability after each change
