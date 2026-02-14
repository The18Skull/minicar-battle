from ai.features_join import build_features_join
from ai.features_prev import build_features
from ai.features_scan import count_roi_points, scan_to_bins


def build_features_mode(
    mode: str,
    *,
    scan,
    prev_scans=None,
    prev_count: int = 2,
    imu=None,
    imu_agg=None,
    ctrl_agg=None,
    roi_min_deg: float,
    roi_max_deg: float,
    bins: int,
    dist_min_m: float,
    dist_max_m: float,
):
    if mode == "scan":
        return scan_to_bins(
            scan,
            roi_min_deg=roi_min_deg,
            roi_max_deg=roi_max_deg,
            bins=bins,
            dist_min_m=dist_min_m,
            dist_max_m=dist_max_m,
        )
    if mode == "prev":
        if prev_scans is None:
            prev_scans = []
        return build_features(
            scan,
            prev_scans,
            imu,
            roi_min_deg=roi_min_deg,
            roi_max_deg=roi_max_deg,
            bins=bins,
            dist_min_m=dist_min_m,
            dist_max_m=dist_max_m,
            prev_count=prev_count,
        )
    if mode == "join":
        return build_features_join(
            scan,
            imu_agg,
            ctrl_agg,
            roi_min_deg=roi_min_deg,
            roi_max_deg=roi_max_deg,
            bins=bins,
            dist_min_m=dist_min_m,
            dist_max_m=dist_max_m,
        )
    raise ValueError(f"Unknown feature mode: {mode}")


__all__ = [
    "scan_to_bins",
    "count_roi_points",
    "build_features",
    "build_features_join",
    "build_features_mode",
]
