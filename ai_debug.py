from collections import deque
import json
import math
from pathlib import Path
import sys
import tkinter as tk

from ai.features import count_roi_points
from ai.infer import AiModel
from tools.scan_viewer import ScanViewerBase


class Viewer(ScanViewerBase):
    def __init__(self, path: Path, pred_steer, pred_throttle, log_steer, log_throttle):
        self.pred_steer = pred_steer
        self.pred_throttle = pred_throttle
        self.log_steer = log_steer
        self.log_throttle = log_throttle
        super().__init__(path, title="AI debug")

    def build_controls(self, ctrl):
        self.label = tk.Label(ctrl, text="")
        self.label.pack(side=tk.RIGHT)

    def render_overlay(self, scan, cx, cy, scale):
        pred_deg = self.pred_steer[self.index] / math.pi * 180.0
        log_deg = self.log_steer[self.index] / math.pi * 180.0
        thr = self.log_throttle[self.index]
        pred_thr = self.pred_throttle[self.index]
        pred_thr_text = "-" if pred_thr is None else f"{pred_thr:.2f}"
        self.label.config(
            text=f"frame {self.index+1}/{len(self.scans)} "
            f"pred={pred_deg:.2f} log={log_deg:.2f} "
            f"thr={thr:.2f} pred_thr={pred_thr_text}"
        )

        # Predicted steering direction (simple visual cue)
        steer = self.pred_steer[self.index]
        line_x = 1.0
        line_y = -steer * 0.5
        x1, y1 = cx, cy
        x2 = cx + line_x * scale
        y2 = cy - line_y * scale
        self.canvas.create_line(x1, y1, x2, y2, fill="#1976d2", width=2)


def _load_log(path: Path):
    scans = []
    log_steer = []
    log_throttle = []
    imus = []
    imu_aggs = []
    ctrl_aggs = []

    with path.open("r", encoding="utf-8") as f:
        for line in f:
            if not line.strip():
                continue

            try:
                obj = json.loads(line)
            except Exception:
                continue

            scan = obj.get("scan")
            if not scan:
                continue
            scans.append(scan)
            log_steer.append(float(obj.get("steer", 0.0) or 0.0))
            log_throttle.append(float(obj.get("throttle", 0.0) or 0.0))
            imus.append(obj.get("imu"))
            imu_aggs.append(obj.get("imu_agg"))
            ctrl_aggs.append(obj.get("ctrl_agg"))

    return scans, log_steer, log_throttle, imus, imu_aggs, ctrl_aggs


def main() -> int:
    if len(sys.argv) < 2:
        print("Usage: python ai_debug.py <file.jsonl> [model_dir]")
        return 2

    path = Path(sys.argv[1])
    if not path.exists():
        print(f"File not found: {path}")
        return 2

    model_dir = Path(sys.argv[2]) if len(sys.argv) > 2 else Path("ai_out")
    model_path = model_dir / "model.onnx"
    stats_path = model_dir / "stats.json"
    if not model_path.exists() or not stats_path.exists():
        print("Missing model.onnx or stats.json")
        return 2

    model = AiModel(model_path, stats_path)
    scans, log_steer, log_throttle, imus, imu_aggs, ctrl_aggs = _load_log(path)
    if not scans:
        print("No scans found in log.")
        return 2

    pred_steer = []
    pred_throttle = []
    prev_scans = deque(maxlen=model.prev_count)
    for scan, imu, imu_agg, ctrl_agg in zip(scans, imus, imu_aggs, ctrl_aggs):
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
            ) > 0:
                prev_scans.appendleft(scan)
        else:
            steer, thr = model.predict_with_context(scan, imu)
        pred_steer.append(steer)
        pred_throttle.append(thr)

    Viewer(path, pred_steer, pred_throttle, log_steer, log_throttle).run()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
