import argparse
import json
from pathlib import Path


def _iter_jsonl(path: Path):
    with path.open("r", encoding="utf-8") as f:
        for line_no, line in enumerate(f, 1):
            line = line.strip()
            if not line:
                continue
            try:
                yield json.loads(line)
            except Exception:
                print(f"warn: skip invalid json at {path}:{line_no}")


def _load_ts(path: Path):
    rows = list(_iter_jsonl(path))
    ts = [float(r.get("t", 0.0)) for r in rows if r.get("t") is not None]
    ts.sort()
    return rows, ts


def _duration(ts):
    if len(ts) < 2:
        return 0.0
    return max(0.0, ts[-1] - ts[0])


def _session_stats(ts, session_gap_s: float):
    if len(ts) < 2:
        return {
            "sessions": 1 if ts else 0,
            "active_duration_s": 0.0,
            "total_span_s": 0.0,
        }

    sessions = 1
    active = 0.0
    for i in range(1, len(ts)):
        dt = ts[i] - ts[i - 1]
        if dt <= 0:
            continue
        if dt > session_gap_s:
            sessions += 1
            continue
        active += dt

    return {
        "sessions": sessions,
        "active_duration_s": active,
        "total_span_s": _duration(ts),
    }


def _rate(count: int, duration_s: float):
    return (count / duration_s) if duration_s > 0 else 0.0


def _fmt_s(seconds: float):
    m = int(seconds // 60)
    s = int(seconds % 60)
    return f"{m:02d}:{s:02d}"


def _find_by_stem(base: Path):
    stem = base.with_suffix("")
    lidar = Path(f"{stem}.lidar.jsonl")
    imu = Path(f"{stem}.imu.jsonl")
    ctrl = Path(f"{stem}.ctrl.jsonl")
    if lidar.exists() and imu.exists() and ctrl.exists():
        return lidar, imu, ctrl
    return None, None, None


def _quality_parallel(lidar_ts, imu_ts, ctrl_ts, window_s: float):
    imu_idx = 0
    ctrl_idx = 0
    imu_counts = []
    ctrl_counts = []

    for t in lidar_ts:
        t0 = t - window_s
        while imu_idx < len(imu_ts) and imu_ts[imu_idx] < t0:
            imu_idx += 1
        while ctrl_idx < len(ctrl_ts) and ctrl_ts[ctrl_idx] < t0:
            ctrl_idx += 1

        i = imu_idx
        while i < len(imu_ts) and imu_ts[i] <= t:
            i += 1
        c_imu = i - imu_idx

        j = ctrl_idx
        while j < len(ctrl_ts) and ctrl_ts[j] <= t:
            j += 1
        c_ctrl = j - ctrl_idx

        imu_counts.append(c_imu)
        ctrl_counts.append(c_ctrl)

    frames = max(1, len(lidar_ts))
    miss_imu = sum(1 for c in imu_counts if c == 0)
    miss_ctrl = sum(1 for c in ctrl_counts if c == 0)
    return {
        "imu_mean": sum(imu_counts) / frames,
        "ctrl_mean": sum(ctrl_counts) / frames,
        "imu_missing_ratio": miss_imu / frames,
        "ctrl_missing_ratio": miss_ctrl / frames,
    }


def _quality_join(rows):
    if not rows:
        return {
            "imu_mean": 0.0,
            "ctrl_mean": 0.0,
            "imu_missing_ratio": 1.0,
            "ctrl_missing_ratio": 1.0,
        }

    imu_counts = []
    ctrl_counts = []
    for r in rows:
        imu = r.get("imu_agg")
        ctrl = r.get("ctrl_agg")
        imu_counts.append(int((imu or {}).get("count", 0)))
        ctrl_counts.append(int((ctrl or {}).get("count", 0)))

    frames = max(1, len(rows))
    miss_imu = sum(1 for c in imu_counts if c == 0)
    miss_ctrl = sum(1 for c in ctrl_counts if c == 0)
    return {
        "imu_mean": sum(imu_counts) / frames,
        "ctrl_mean": sum(ctrl_counts) / frames,
        "imu_missing_ratio": miss_imu / frames,
        "ctrl_missing_ratio": miss_ctrl / frames,
    }


def _recommendation(duration_s: float):
    # Practical targets for current pipeline.
    target_min_s = 20 * 60
    target_good_s = 40 * 60

    if duration_s < target_min_s:
        left = target_min_s - duration_s
        return f"too_small: record at least +{_fmt_s(left)} more"
    if duration_s < target_good_s:
        left = target_good_s - duration_s
        return f"ok_start: better +{_fmt_s(left)} more for stability"
    return "good: enough data for first serious training run"


def main():
    parser = argparse.ArgumentParser(
        description="Report dataset quality for RC AI logs (join or parallel streams)."
    )
    parser.add_argument(
        "path",
        type=Path,
        help=(
            "Either joined jsonl file, or base name for parallel logs "
            "(e.g. run.jsonl -> run.lidar.jsonl/run.imu.jsonl/run.ctrl.jsonl)."
        ),
    )
    parser.add_argument(
        "--window",
        type=float,
        default=0.12,
        help="Aggregation window in seconds for parallel quality checks.",
    )
    parser.add_argument(
        "--session-gap",
        type=float,
        default=30.0,
        help="Gap threshold (seconds) to split multiple sessions inside one log.",
    )
    args = parser.parse_args()

    lidar, imu, ctrl = _find_by_stem(args.path)
    if lidar and imu and ctrl:
        lidar_rows, lidar_ts = _load_ts(lidar)
        imu_rows, imu_ts = _load_ts(imu)
        ctrl_rows, ctrl_ts = _load_ts(ctrl)

        lidar_session = _session_stats(lidar_ts, args.session_gap)
        lidar_dur = lidar_session["active_duration_s"]
        q = _quality_parallel(lidar_ts, imu_ts, ctrl_ts, args.window)

        print("mode=parallel")
        print(
            f"lidar_frames={len(lidar_rows)} sessions={lidar_session['sessions']} "
            f"duration_active={_fmt_s(lidar_dur)} duration_total={_fmt_s(lidar_session['total_span_s'])} "
            f"lidar_hz={_rate(len(lidar_rows), lidar_dur):.2f}"
        )
        print(
            f"imu_rows={len(imu_rows)} imu_hz={_rate(len(imu_rows), _duration(imu_ts)):.2f} "
            f"ctrl_rows={len(ctrl_rows)} ctrl_hz={_rate(len(ctrl_rows), _duration(ctrl_ts)):.2f}"
        )
        print(
            f"per_lidar imu_mean={q['imu_mean']:.2f} ctrl_mean={q['ctrl_mean']:.2f} "
            f"imu_miss={q['imu_missing_ratio']*100:.1f}% ctrl_miss={q['ctrl_missing_ratio']*100:.1f}%"
        )
        print(f"recommendation={_recommendation(lidar_dur)}")
        return

    rows, ts = _load_ts(args.path)
    if not rows:
        raise SystemExit(f"Empty or invalid file: {args.path}")

    session = _session_stats(ts, args.session_gap)
    dur = session["active_duration_s"]
    has_join = any(("imu_agg" in r) or ("ctrl_agg" in r) for r in rows)
    if has_join:
        q = _quality_join(rows)
        mode = "join"
    else:
        imu_present = sum(1 for r in rows if r.get("imu") is not None)
        q = {
            "imu_mean": float(imu_present) / max(1, len(rows)),
            "ctrl_mean": 1.0,
            "imu_missing_ratio": 1.0 - (float(imu_present) / max(1, len(rows))),
            "ctrl_missing_ratio": 0.0,
        }
        mode = "scan"

    print(f"mode={mode}")
    print(
        f"rows={len(rows)} sessions={session['sessions']} "
        f"duration_active={_fmt_s(dur)} duration_total={_fmt_s(session['total_span_s'])} "
        f"scan_hz={_rate(len(rows), dur):.2f}"
    )
    if mode == "join":
        print(
            f"per_lidar imu_mean={q['imu_mean']:.2f} ctrl_mean={q['ctrl_mean']:.2f} "
            f"imu_miss={q['imu_missing_ratio']*100:.1f}% ctrl_miss={q['ctrl_missing_ratio']*100:.1f}%"
        )
    else:
        print(
            f"imu_present={q['imu_mean']*100:.1f}% "
            f"imu_missing={q['imu_missing_ratio']*100:.1f}%"
        )
    print(f"recommendation={_recommendation(dur)}")


if __name__ == "__main__":
    main()
