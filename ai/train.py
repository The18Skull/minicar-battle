import argparse
from collections import deque
import json
from pathlib import Path
import random

import numpy as np
import torch
from torch import nn
from torch.utils.data import DataLoader, TensorDataset

from ai.features import build_features_mode, count_roi_points


def _load_rows(path: Path):
    rows = []
    with path.open("r", encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            rows.append(json.loads(line))
    return rows


def _build_dataset(
    rows,
    *,
    roi_min_deg,
    roi_max_deg,
    bins,
    dist_min_m,
    dist_max_m,
    min_points,
    prev_count,
    out_dim,
    feature_mode,
):
    xs = []
    ys = []
    prev_front_scans = deque(maxlen=max(0, prev_count))
    mode_counts = {"scan": 0, "prev": 0, "join": 0}

    for row in rows:
        scan = row.get("scan") or []
        if not scan:
            continue

        curr_points = count_roi_points(
            scan,
            roi_min_deg=roi_min_deg,
            roi_max_deg=roi_max_deg,
            dist_min_m=dist_min_m,
            dist_max_m=dist_max_m,
        )
        if curr_points < min_points and not prev_front_scans:
            continue

        steer = row.get("steer")
        if steer is None:
            continue

        if out_dim == 1:
            y = [float(steer)]
        else:
            thr = row.get("throttle")
            if thr is None:
                continue
            y = [float(steer), float(thr)]

        mode = "scan"
        imu = row.get("imu")
        imu_agg = row.get("imu_agg")
        ctrl_agg = row.get("ctrl_agg")

        if feature_mode == "auto":
            if imu_agg is not None or ctrl_agg is not None:
                mode = "join"
            elif imu is not None:
                mode = "prev"
        elif feature_mode == "join":
            mode = "join"
        elif feature_mode == "prev":
            mode = "prev"
            # Allow training prev from joined logs produced by drive_logger_parallel + join_logs.
            if imu is None and imu_agg is not None:
                imu = {
                    "yaw_rate": float(imu_agg.get("yaw_rate_mean", 0.0)),
                    "accel_mag": float(imu_agg.get("accel_mag_mean", 0.0)),
                }
        else:
            mode = "scan"

        x = build_features_mode(
            mode,
            scan=scan,
            prev_scans=prev_front_scans,
            prev_count=prev_count,
            imu=imu,
            imu_agg=imu_agg,
            ctrl_agg=ctrl_agg,
            roi_min_deg=roi_min_deg,
            roi_max_deg=roi_max_deg,
            bins=bins,
            dist_min_m=dist_min_m,
            dist_max_m=dist_max_m,
        )
        xs.append(x)
        ys.append(y)
        mode_counts[mode] += 1
        if curr_points >= min_points:
            prev_front_scans.appendleft(scan)
    if not xs:
        raise RuntimeError("No valid samples in dataset.")

    x = np.asarray(xs, dtype=np.float32)
    y = np.asarray(ys, dtype=np.float32)
    if feature_mode == "auto":
        if mode_counts["join"] > 0:
            feature_mode = "join"
        elif mode_counts["prev"] > 0:
            feature_mode = "prev"
        else:
            feature_mode = "scan"
    return x, y, feature_mode


def _make_model(input_dim: int, out_dim: int):
    return nn.Sequential(
        nn.Linear(input_dim, 64),
        nn.ReLU(),
        nn.Linear(64, 32),
        nn.ReLU(),
        nn.Linear(32, out_dim),
        nn.Tanh(),
    )


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("data", type=Path, help="Input jsonl log (drive log or joined log)")
    parser.add_argument("--out", type=Path, default=Path("ai_out"), help="Output directory")
    parser.add_argument("--roi-min", type=float, default=-90.0, help="ROI min angle (deg)")
    parser.add_argument("--roi-max", type=float, default=90.0, help="ROI max angle (deg)")
    parser.add_argument("--bins", type=int, default=90, help="Number of angle bins in ROI")
    parser.add_argument("--dist-min", type=float, default=0.2, help="Min distance (m)")
    parser.add_argument("--dist-max", type=float, default=4.0, help="Max distance (m)")
    parser.add_argument("--min-points", type=int, default=5, help="Min ROI points per scan")
    parser.add_argument("--prev-count", type=int, default=2, help="Number of previous scans used in prev mode")
    parser.add_argument(
        "--feature-mode",
        choices=["auto", "scan", "prev", "join"],
        default="auto",
        help="Force feature mode instead of auto-detection",
    )
    parser.add_argument("--out-dim", type=int, choices=[1, 2], default=1, help="1=steer, 2=steer+throttle")
    parser.add_argument("--epochs", type=int, default=20, help="Training epochs")
    parser.add_argument("--batch", type=int, default=128, help="Batch size")
    parser.add_argument("--lr", type=float, default=1e-3, help="Learning rate")
    parser.add_argument("--seed", type=int, default=42, help="Random seed")
    args = parser.parse_args()

    random.seed(args.seed)
    np.random.seed(args.seed)
    torch.manual_seed(args.seed)

    rows = _load_rows(args.data)
    x, y, feature_mode = _build_dataset(
        rows,
        roi_min_deg=args.roi_min,
        roi_max_deg=args.roi_max,
        bins=args.bins,
        dist_min_m=args.dist_min,
        dist_max_m=args.dist_max,
        min_points=args.min_points,
        prev_count=args.prev_count,
        out_dim=args.out_dim,
        feature_mode=args.feature_mode,
    )

    idx = np.arange(len(x))
    np.random.shuffle(idx)
    split = int(0.9 * len(idx))
    tr_idx = idx[:split]
    va_idx = idx[split:]

    x_mean = x[tr_idx].mean(axis=0)
    x_std = x[tr_idx].std(axis=0) + 1e-6
    x_norm = (x - x_mean) / x_std

    x_tr = torch.from_numpy(x_norm[tr_idx])
    y_tr = torch.from_numpy(y[tr_idx])
    x_va = torch.from_numpy(x_norm[va_idx])
    y_va = torch.from_numpy(y[va_idx])

    train_loader = DataLoader(TensorDataset(x_tr, y_tr), batch_size=args.batch, shuffle=True)

    model = _make_model(x.shape[1], args.out_dim)
    opt = torch.optim.Adam(model.parameters(), lr=args.lr)
    loss_fn = nn.MSELoss()

    for epoch in range(1, args.epochs + 1):
        model.train()
        total = 0.0
        for xb, yb in train_loader:
            pred = model(xb)
            loss = loss_fn(pred, yb)
            opt.zero_grad()
            loss.backward()
            opt.step()
            total += loss.item() * xb.size(0)
        train_loss = total / max(1, len(x_tr))

        model.eval()
        with torch.no_grad():
            val_pred = model(x_va) if len(x_va) else None
            val_loss = loss_fn(val_pred, y_va).item() if val_pred is not None else 0.0
        print(f"epoch {epoch} train={train_loss:.4f} val={val_loss:.4f}")

    args.out.mkdir(parents=True, exist_ok=True)
    stats = {
        "roi_min_deg": args.roi_min,
        "roi_max_deg": args.roi_max,
        "bins": args.bins,
        "dist_min_m": args.dist_min,
        "dist_max_m": args.dist_max,
        "min_points": args.min_points,
        "prev_count": args.prev_count,
        "out_dim": args.out_dim,
        "feature_mode": feature_mode,
        "x_mean": x_mean.tolist(),
        "x_std": x_std.tolist(),
    }
    (args.out / "stats.json").write_text(json.dumps(stats), encoding="utf-8")

    onnx_path = args.out / "model.onnx"
    dummy = torch.zeros((1, x.shape[1]), dtype=torch.float32)
    torch.onnx.export(model, dummy, onnx_path, input_names=["x"], output_names=["y"], opset_version=14)
    print(f"saved {onnx_path}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
