from ai.features_scan import scan_to_bins


def build_features(
    scan,
    prev_scans,
    imu,
    *,
    roi_min_deg: float,
    roi_max_deg: float,
    bins: int,
    dist_min_m: float,
    dist_max_m: float,
    prev_count: int = 2,
):
    cur = scan_to_bins(
        scan,
        roi_min_deg=roi_min_deg,
        roi_max_deg=roi_max_deg,
        bins=bins,
        dist_min_m=dist_min_m,
        dist_max_m=dist_max_m,
    )
    prev_scans = prev_scans or []
    prev_count = max(0, int(prev_count))
    prev_feat = []
    prev_valid_flags = []
    empty_prev = [dist_max_m] * max(1, bins)
    for i in range(prev_count):
        ps = prev_scans[i] if i < len(prev_scans) else None
        if ps:
            prev_feat.extend(
                scan_to_bins(
                    ps,
                    roi_min_deg=roi_min_deg,
                    roi_max_deg=roi_max_deg,
                    bins=bins,
                    dist_min_m=dist_min_m,
                    dist_max_m=dist_max_m,
                )
            )
            prev_valid_flags.append(1.0)
        else:
            prev_feat.extend(empty_prev)
            prev_valid_flags.append(0.0)

    imu_valid = 0.0
    yaw_rate = 0.0
    accel_mag = 0.0
    if imu:
        imu_valid = 1.0
        yaw_rate = float(imu.get("yaw_rate", 0.0))
        accel_mag = float(imu.get("accel_mag", 0.0))

    return cur + prev_feat + [yaw_rate, accel_mag] + prev_valid_flags + [imu_valid]
