from ai.features_scan import scan_to_bins


def build_features_join(
    scan,
    imu_agg,
    ctrl_agg,
    *,
    roi_min_deg: float,
    roi_max_deg: float,
    bins: int,
    dist_min_m: float,
    dist_max_m: float,
):
    cur = scan_to_bins(
        scan,
        roi_min_deg=roi_min_deg,
        roi_max_deg=roi_max_deg,
        bins=bins,
        dist_min_m=dist_min_m,
        dist_max_m=dist_max_m,
    )

    imu_agg = imu_agg or {}
    imu_feat = [
        float(imu_agg.get("yaw_rate_mean", 0.0)),
        float(imu_agg.get("yaw_rate_min", 0.0)),
        float(imu_agg.get("yaw_rate_max", 0.0)),
        float(imu_agg.get("accel_mag_mean", 0.0)),
        float(imu_agg.get("accel_mag_min", 0.0)),
        float(imu_agg.get("accel_mag_max", 0.0)),
        float(imu_agg.get("count", 0.0)),
    ]
    return cur + imu_feat
