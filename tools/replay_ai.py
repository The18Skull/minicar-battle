import argparse
from collections import deque
import json
from pathlib import Path

from ai.features import count_roi_points
from ai.infer import AiModel


def _load_rows(path: Path) -> list[dict]:
    rows: list[dict] = []
    with path.open("r", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            obj = json.loads(line)
            if obj.get("scan"):
                rows.append(obj)
    return rows


def _agg_imu(rows: list[dict]) -> dict | None:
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


def _predict_debug_style(model: AiModel, rows: list[dict]) -> tuple[list[float], list[float | None]]:
    pred_steer: list[float] = []
    pred_thr: list[float | None] = []
    prev_scans = deque(maxlen=model.prev_count)
    for row in rows:
        scan = row.get("scan") or []
        imu = row.get("imu")
        imu_agg = row.get("imu_agg")

        if model.feature_mode == "join":
            steer, thr = model.predict_with_join(scan, imu_agg, None)
        elif model.feature_mode == "prev":
            steer, thr = model.predict_with_context(scan, imu, prev_scans=prev_scans)
            if count_roi_points(
                scan,
                roi_min_deg=model.roi_min_deg,
                roi_max_deg=model.roi_max_deg,
                dist_min_m=model.dist_min_m,
                dist_max_m=model.dist_max_m,
            ) >= model.min_points:
                prev_scans.appendleft(scan)
        else:
            steer, thr = model.predict_with_context(scan, imu)
        pred_steer.append(steer)
        pred_thr.append(thr)
    return pred_steer, pred_thr


def _predict_runtime_style(
    model: AiModel,
    rows: list[dict],
    window_s: float,
) -> tuple[list[float], list[float | None]]:
    pred_steer: list[float] = []
    pred_thr: list[float | None] = []
    prev_scans = deque(maxlen=model.prev_count)
    imu_rows: list[dict] = []

    for row in rows:
        t = float(row.get("t", 0.0))
        scan = row.get("scan") or []
        imu = row.get("imu")
        if imu is not None:
            imu_rows.append({"t": t, "imu": imu})
        imu_rows = [r for r in imu_rows if r["t"] >= t - window_s]

        if model.feature_mode == "join":
            # For joined logs prefer precomputed imu_agg; for raw logs emulate runtime window.
            imu_agg = row.get("imu_agg")
            if imu_agg is None:
                imu_agg = _agg_imu(imu_rows)
            steer, thr = model.predict_with_join(scan, imu_agg, None)
        elif model.feature_mode == "prev":
            steer, thr = model.predict_with_context(scan, imu, prev_scans=prev_scans)
            if count_roi_points(
                scan,
                roi_min_deg=model.roi_min_deg,
                roi_max_deg=model.roi_max_deg,
                dist_min_m=model.dist_min_m,
                dist_max_m=model.dist_max_m,
            ) >= model.min_points:
                prev_scans.appendleft(scan)
        else:
            steer, thr = model.predict_with_context(scan, imu)

        pred_steer.append(steer)
        pred_thr.append(thr)

    return pred_steer, pred_thr


def main() -> int:
    parser = argparse.ArgumentParser(description="Compare ai_debug-style and ai.py runtime-style predictions on one log.")
    parser.add_argument("log", type=Path, help="Input jsonl with scan rows")
    parser.add_argument("model_dir", type=Path, help="Directory with model.onnx and stats.json")
    parser.add_argument("--window", type=float, default=0.12, help="Runtime IMU window for raw logs")
    parser.add_argument("--top", type=int, default=20, help="How many largest diffs to print")
    args = parser.parse_args()

    model = AiModel(args.model_dir / "model.onnx", args.model_dir / "stats.json")
    rows = _load_rows(args.log)
    if not rows:
        raise SystemExit("No scan rows in input log")

    dbg_s, dbg_t = _predict_debug_style(model, rows)
    run_s, run_t = _predict_runtime_style(model, rows, args.window)

    diffs = []
    for i, (a, b) in enumerate(zip(dbg_s, run_s), start=1):
        diffs.append((abs(a - b), i, a, b))
    diffs.sort(reverse=True, key=lambda x: x[0])

    mae = sum(d[0] for d in diffs) / len(diffs)
    max_d = diffs[0][0] if diffs else 0.0
    print(f"rows={len(rows)} mode={model.feature_mode} steer_mae={mae:.6f} steer_max={max_d:.6f}")

    if model.out_dim > 1:
        td = []
        for i, (a, b) in enumerate(zip(dbg_t, run_t), start=1):
            if a is None or b is None:
                continue
            td.append((abs(a - b), i, a, b))
        if td:
            td.sort(reverse=True, key=lambda x: x[0])
            tmae = sum(d[0] for d in td) / len(td)
            tmax = td[0][0]
            print(f"throttle_mae={tmae:.6f} throttle_max={tmax:.6f}")

    top_n = max(1, args.top)
    print(f"Top {top_n} steer diffs:")
    for d, idx, a, b in diffs[:top_n]:
        print(f"  frame={idx} diff={d:.6f} debug={a:.6f} runtime={b:.6f}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
