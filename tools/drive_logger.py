import errno
import json
import sys
import time

from config import Config
from sensors.ld06 import LD06
from sensors.imu_icm20948 import IMU
from tools.control import (
    CarController,
    find_device,
    init_actuators,
    norm_abs,
    EV_ABS,
    ABS_X,
    ABS_Z,
    ABS_RZ,
)


def _open_device(dev_path: str | None):
    dev = find_device(dev_path)
    print(f"Using input device: {dev.path} ({dev.name})")
    try:
        dev.set_nonblocking(True)
    except Exception:
        pass
    return dev


def init_imu(cfg: Config) -> IMU | None:
    try:
        imu = IMU(yaw_sign=cfg.imu_yaw_sign, gyro_units=cfg.imu_gyro_units)
        print("IMU initialized")
        return imu
    except Exception:
        print("IMU init failed -> running without IMU")


def init_lidar(cfg: Config, sync_to_zero: bool = False) -> LD06:
    lidar = LD06(
        port=cfg.lidar_port,
        baud=cfg.lidar_baud,
        offset_deg=cfg.angle_offset_deg,
        sync_to_zero=sync_to_zero,
    )
    print(f"LiDAR initialized (port={cfg.lidar_port} baud={cfg.lidar_baud})")
    return lidar


def poll_imu(
    cfg: Config,
    imu: IMU | None,
    last_imu_retry: float,
    imu_retry_s: float,
) -> tuple[IMU | None, dict | None, float]:
    now = time.time()
    if imu is None and (now - last_imu_retry) >= imu_retry_s:
        imu = init_imu(cfg)
        last_imu_retry = now
    if imu is not None:
        try:
            imu_data = imu.read()
        except Exception:
            imu = None
            imu_data = None
            last_imu_retry = now
            print("IMU read failed -> disabling IMU")
    else:
        imu_data = None
    return imu, imu_data, last_imu_retry


def _exhaust_events(dev) -> list:
    last_events = {
        ABS_X: None,
        ABS_Z: None,
        ABS_RZ: None,
    }

    while True:
        event = dev.read_one()
        if event is None:
            break
        if event.type != EV_ABS:
            continue
        if event.code in last_events:
            last_events[event.code] = event

    return [event for event in last_events.values() if event]


def _held_input(dev, deadzone: float = 0.05) -> bool:
    try:
        info_x = dev.absinfo(ABS_X)
        info_z = dev.absinfo(ABS_Z)
        info_rz = dev.absinfo(ABS_RZ)
    except Exception:
        return False

    if info_x and abs(norm_abs(dev, ABS_X, info_x.value) * 2.0 - 1.0) > deadzone:
        return True
    if info_z and norm_abs(dev, ABS_Z, info_z.value) > deadzone:
        return True
    if info_rz and norm_abs(dev, ABS_RZ, info_rz.value) > deadzone:
        return True
    return False


def main():
    out_path = sys.argv[1] if len(sys.argv) > 1 else "drive_log.jsonl"

    dev_path = sys.argv[2] if len(sys.argv) > 2 else None
    dev = _open_device(dev_path)

    cfg = Config()
    lidar = init_lidar(cfg, sync_to_zero=True)
    act = init_actuators(cfg)
    controller = CarController(cfg)

    imu = init_imu(cfg)
    last_imu_retry = time.time()
    imu_retry_s = 2.0

    period = 1.0 / cfg.control_hz
    last_input_t = time.time()
    last_log = time.time()
    deadman_s = 0.20

    n = 0
    rows: list[dict] = []
    try:
        while True:
            t0 = time.time()

            try:
                events = _exhaust_events(dev)
            except OSError as exc:
                if exc.errno in (errno.ENODEV, errno.EIO):
                    print("Controller disconnected")
                    return
                raise

            updated = False
            for event in events:
                updated |= controller.handle_event(dev, event)
            if updated or _held_input(dev, controller.deadzone):
                last_input_t = t0
            if (t0 - last_input_t) > deadman_s:
                controller.reset_controls()
            steering_us, esc_us = controller.apply_controls(act)

            scan = lidar.read_scan(span_deg=cfg.lidar_span_deg)
            if scan:
                imu, imu_data, last_imu_retry = poll_imu(
                    cfg,
                    imu,
                    last_imu_retry,
                    imu_retry_s,
                )

                row = {
                    "t": t0,
                    "scan": scan,
                    "steer": controller.steer,
                    "throttle": controller.throttle,
                    "steer_us": steering_us,
                    "esc_us": esc_us,
                }
                if imu_data is not None:
                    row["imu"] = imu_data
                rows.append(row)
                n += 1

                if t0 - last_log >= 2.0:
                    hz = n / (t0 - last_log)
                    imu_status = "on" if imu is not None else "off"
                    print(
                        f"hz={hz:.1f} scans={n} steer={controller.steer:.2f} "
                        f"thr={controller.throttle:.2f} steer_us={steering_us} "
                        f"esc_us={esc_us} imu={imu_status} out={out_path}"
                    )
                    n = 0
                    last_log = t0

            dt = time.time() - t0
            sleep_t = period - dt
            if sleep_t > 0:
                time.sleep(sleep_t)
    except KeyboardInterrupt:
        pass
    finally:
        if rows:
            with open(out_path, "w", encoding="utf-8") as f:
                for row in rows:
                    f.write(json.dumps(row, separators=(",", ":")) + "\n")
            print(f"Saved {len(rows)} rows -> {out_path}")
        act.stop()
        lidar.close()


if __name__ == "__main__":
    main()
