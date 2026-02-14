from collections import deque
import math
from pathlib import Path
import sys
import time

from ai.features import count_roi_points
from ai.infer import AiModel
from config import Config
from tools.drive_logger import (
    CarController,
    init_actuators,
    init_lidar,
    init_imu,
    poll_imu,
)
from utils import angle_in_sector, clamp, polar_to_xy


def _min_front(scan, cfg: Config) -> float:
    front_vals = []
    for ang, dist in scan:
        if dist <= 0:
            continue
        if dist < cfg.dist_min_m or dist > cfg.dist_max_m:
            continue
        if not angle_in_sector(ang, cfg.front_sector_deg):
            continue
        x, _ = polar_to_xy(ang, dist)
        if x < cfg.front_x_min_m:
            continue
        front_vals.append(dist)
    if len(front_vals) < cfg.front_min_points:
        return float("nan")

    front_vals.sort()
    idx = int((cfg.front_percentile / 100.0) * (len(front_vals) - 1))
    idx = max(0, min(idx, len(front_vals) - 1))
    return front_vals[idx]


def _apply_throttle_modifiers(cfg: Config, throttle: float, steer: float, min_front: float) -> float:
    throttle -= cfg.throttle_steer_penalty * (abs(steer) ** cfg.throttle_curve_exp)
    if not math.isnan(min_front) and min_front < cfg.front_trigger_m:
        span = max(1e-6, cfg.front_trigger_m)
        factor = max(0.0, min(1.0, (cfg.front_trigger_m - min_front) / span))
        throttle -= cfg.throttle_front_penalty * factor
    return clamp(throttle, cfg.throttle_min, cfg.throttle_max)


def _throttle_from_steer(cfg: Config, steer: float, min_front: float) -> float:
    return _apply_throttle_modifiers(cfg, cfg.throttle_base, steer, min_front)


def _throttle_from_pred(cfg: Config, thr_pred: float, steer: float, min_front: float) -> float:
    thr_pred = clamp(thr_pred, -1.0, 1.0)
    throttle = cfg.throttle_base + thr_pred * (cfg.throttle_max - cfg.throttle_base)
    return _apply_throttle_modifiers(cfg, throttle, steer, min_front)


def _agg_imu(rows):
    if not rows:
        return None

    yaw = [r.get("imu", {}).get("yaw_rate", 0.0) for r in rows]
    acc = [r.get("imu", {}).get("accel_mag", 0.0) for r in rows]
    if not yaw:
        return None

    return {
        "yaw_rate_mean": sum(yaw) / len(yaw),
        "yaw_rate_min": min(yaw),
        "yaw_rate_max": max(yaw),
        "accel_mag_mean": sum(acc) / len(acc),
        "accel_mag_min": min(acc),
        "accel_mag_max": max(acc),
        "count": len(rows),
    }


def main() -> int:
    cfg = Config()

    model_dir = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("ai_out")
    model_path = model_dir / "model.onnx"
    stats_path = model_dir / "stats.json"
    if not model_path.exists() or not stats_path.exists():
        raise RuntimeError(f"Missing {model_path} or {stats_path}")

    model = AiModel(model_path, stats_path)
    lidar = init_lidar(cfg, sync_to_zero=False)
    act = init_actuators(cfg)
    controller = CarController(cfg)

    imu = init_imu(cfg)
    last_imu_retry = time.time()
    imu_retry_s = 2.0

    period = 1.0 / cfg.control_hz
    last_stat_t = time.time()
    last_scan_t = time.time()

    window_s = 0.12
    imu_rows = []
    prev_scans = deque(maxlen=model.prev_count)

    n = 0
    try:
        while True:
            t0 = time.time()
            scan = lidar.read_scan(span_deg=cfg.lidar_span_deg)
            if scan:
                last_scan_t = t0
            scan_age = t0 - last_scan_t

            imu, imu_data, last_imu_retry = poll_imu(
                cfg,
                imu,
                last_imu_retry,
                imu_retry_s,
            )
            if imu_data is not None:
                imu_rows.append({"t": t0, "imu": imu_data})

            imu_rows = [r for r in imu_rows if r["t"] >= t0 - window_s]

            if not scan or scan_age > cfg.lidar_timeout_s:
                steer = 0.0
                throttle = 0.0
            else:
                imu_agg = _agg_imu(imu_rows)

                if model.feature_mode == "join":
                    steer, thr_pred = model.predict_with_join(scan, imu_agg, None)
                elif model.feature_mode == "prev":
                    steer, thr_pred = model.predict_with_context(scan, imu_data, prev_scans=prev_scans)
                    if count_roi_points(
                        scan,
                        roi_min_deg=model.roi_min_deg,
                        roi_max_deg=model.roi_max_deg,
                        dist_min_m=model.dist_min_m,
                        dist_max_m=model.dist_max_m,
                    ) >= model.min_points:
                        prev_scans.appendleft(scan)
                else:
                    steer, thr_pred = model.predict_with_context(scan, imu_data)

                min_front = _min_front(scan, cfg)
                if not math.isnan(min_front) and min_front < cfg.emergency_front_m:
                    throttle = 0.0
                else:
                    if thr_pred is None:
                        throttle = _throttle_from_steer(cfg, steer, min_front)
                    else:
                        throttle = _throttle_from_pred(cfg, thr_pred, steer, min_front)

            controller.steer = steer
            controller.throttle = throttle
            controller.apply_controls(act)

            n += 1
            now = time.time()
            if now - last_stat_t >= 1.0:
                hz = n / (now - last_stat_t)
                print(f"hz={hz:.1f} steer={steer:.2f} thr={throttle:.2f} scan_age={scan_age:.2f}")
                n = 0
                last_stat_t = now

            dt = time.time() - t0
            sleep_t = period - dt
            if sleep_t > 0:
                time.sleep(sleep_t)
    except KeyboardInterrupt:
        pass
    finally:
        act.stop()
        lidar.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
