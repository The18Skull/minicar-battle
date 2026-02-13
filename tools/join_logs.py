import argparse
import json
from pathlib import Path
import statistics


def _load_jsonl(path: Path):
    rows = []
    with path.open("r", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            rows.append(json.loads(line))
    return rows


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


def _agg_ctrl(rows):
    if not rows:
        return None

    steer = [r.get("steer", 0.0) for r in rows]
    thr = [r.get("throttle", 0.0) for r in rows]
    if not steer:
        return None

    return {
        "steer_last": steer[-1],
        "throttle_last": thr[-1],
        "steer_median": float(statistics.median(steer)),
        "throttle_median": float(statistics.median(thr)),
        "steer_mean": sum(steer) / len(steer),
        "throttle_mean": sum(thr) / len(thr),
        "count": len(rows),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("lidar", type=Path)
    parser.add_argument("imu", type=Path)
    parser.add_argument("ctrl", type=Path)
    parser.add_argument("--out", type=Path, default=Path("drive_join.jsonl"))
    parser.add_argument("--window", type=float, default=0.12)
    parser.add_argument("--ctrl-lag", type=float, default=0.05)
    parser.add_argument("--ctrl-target", choices=("median", "last", "mean"), default="median")
    args = parser.parse_args()
    if args.ctrl_lag < 0.0:
        raise SystemExit("--ctrl-lag must be >= 0")

    lidar_rows = _load_jsonl(args.lidar)
    imu_rows = _load_jsonl(args.imu)
    ctrl_rows = _load_jsonl(args.ctrl)

    if not imu_rows:
        raise SystemExit(f"IMU log is empty: {args.imu}")
    if not ctrl_rows:
        raise SystemExit(f"CTRL log is empty: {args.ctrl}")

    lidar_rows.sort(key=lambda r: r.get("t", 0.0))
    imu_rows.sort(key=lambda r: r.get("t", 0.0))
    ctrl_rows.sort(key=lambda r: r.get("t", 0.0))

    imu_idx = 0
    ctrl_idx = 0

    out = []
    for lr in lidar_rows:
        t = float(lr.get("t", 0.0))
        t0 = t - args.window
        t_ctrl_max = t - args.ctrl_lag

        while imu_idx < len(imu_rows) and imu_rows[imu_idx].get("t", 0.0) < t0:
            imu_idx += 1
        while ctrl_idx < len(ctrl_rows) and ctrl_rows[ctrl_idx].get("t", 0.0) < t0:
            ctrl_idx += 1

        imu_slice = []
        i = imu_idx
        while i < len(imu_rows) and imu_rows[i].get("t", 0.0) <= t:
            imu_slice.append(imu_rows[i])
            i += 1

        ctrl_slice = []
        j = ctrl_idx
        while j < len(ctrl_rows) and ctrl_rows[j].get("t", 0.0) < t_ctrl_max:
            ctrl_slice.append(ctrl_rows[j])
            j += 1

        imu_agg = _agg_imu(imu_slice)
        ctrl_agg = _agg_ctrl(ctrl_slice)

        row = {
            "t": t,
            "scan": lr.get("scan") or [],
            "imu_agg": imu_agg,
            "ctrl_agg": ctrl_agg,
        }
        if ctrl_agg is not None:
            if args.ctrl_target == "last":
                row["steer"] = ctrl_agg.get("steer_last")
                row["throttle"] = ctrl_agg.get("throttle_last")
            elif args.ctrl_target == "mean":
                row["steer"] = ctrl_agg.get("steer_mean")
                row["throttle"] = ctrl_agg.get("throttle_mean")
            else:
                row["steer"] = ctrl_agg.get("steer_median")
                row["throttle"] = ctrl_agg.get("throttle_median")
        out.append(row)

    with args.out.open("w", encoding="utf-8") as f:
        for row in out:
            f.write(json.dumps(row, separators=(",", ":")) + "\n")

    print(
        f"Saved {len(out)} rows -> {args.out} "
        f"(window={args.window:.3f}s ctrl_lag={args.ctrl_lag:.3f}s ctrl_target={args.ctrl_target})"
    )


if __name__ == "__main__":
    main()
