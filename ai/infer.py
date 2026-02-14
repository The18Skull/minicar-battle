import json
from pathlib import Path

import onnxruntime as ort

from ai.features import build_features_mode


class AiModel:
    def __init__(self, model_path: Path, stats_path: Path):
        self.session = ort.InferenceSession(str(model_path), providers=["CPUExecutionProvider"])

        stats: dict = json.loads(stats_path.read_text(encoding="utf-8"))
        self.roi_min_deg = stats["roi_min_deg"]
        self.roi_max_deg = stats["roi_max_deg"]
        self.bins = stats["bins"]
        self.dist_min_m = stats["dist_min_m"]
        self.dist_max_m = stats["dist_max_m"]
        self.min_points = int(stats.get("min_points", 1))
        self.prev_count = int(stats.get("prev_count", 2))
        self.out_dim = int(stats.get("out_dim", 1))
        self.feature_mode = stats.get("feature_mode", "scan")
        self.x_mean = stats["x_mean"]
        self.x_std = stats["x_std"]

    def predict(
        self,
        scan,
        *,
        prev_scans=None,
        imu=None,
        imu_agg=None,
        ctrl_agg=None,
    ):
        if prev_scans is None:
            prev_scans = []
        x = build_features_mode(
            self.feature_mode,
            scan=scan,
            prev_scans=prev_scans,
            prev_count=self.prev_count,
            imu=imu,
            imu_agg=imu_agg,
            ctrl_agg=ctrl_agg,
            roi_min_deg=self.roi_min_deg,
            roi_max_deg=self.roi_max_deg,
            bins=self.bins,
            dist_min_m=self.dist_min_m,
            dist_max_m=self.dist_max_m,
        )
        if len(x) != len(self.x_mean):
            raise RuntimeError(
                f"Feature size mismatch: got {len(x)}, expected {len(self.x_mean)}."
            )

        x_norm = [(v - m) / s for v, m, s in zip(x, self.x_mean, self.x_std)]
        out = self.session.run(None, {"x": [x_norm]})[0][0]

        if self.out_dim == 1:
            return float(out[0]), None
        return float(out[0]), float(out[1])

    def predict_with_context(self, scan, imu, prev_scans=None):
        return self.predict(
            scan,
            prev_scans=prev_scans,
            imu=imu,
        )

    def predict_with_join(self, scan, imu_agg, ctrl_agg):
        return self.predict(scan, imu_agg=imu_agg, ctrl_agg=ctrl_agg)
