from ai.features_scan import scan_to_bins


def build_features(
    scan,
    prev_scan,
    imu,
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
    if prev_scan:
        prev = scan_to_bins(
            prev_scan,
            roi_min_deg=roi_min_deg,
            roi_max_deg=roi_max_deg,
            bins=bins,
            dist_min_m=dist_min_m,
            dist_max_m=dist_max_m,
        )
        prev_valid = 1.0
    else:
        prev = [dist_max_m] * max(1, bins)
        prev_valid = 0.0

    imu_valid = 0.0
    yaw_rate = 0.0
    accel_mag = 0.0
    if imu:
        imu_valid = 1.0
        yaw_rate = float(imu.get("yaw_rate", 0.0))
        accel_mag = float(imu.get("accel_mag", 0.0))

    return cur + prev + [yaw_rate, accel_mag, prev_valid, imu_valid]
