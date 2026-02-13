import errno
import json
from pathlib import Path
import sys
import threading
import time

from config import Config
from sensors.ld06 import LD06
from tools.control import (
    CarController,
    find_device,
    init_actuators,
)
from tools.drive_logger import (
    init_imu,
    init_lidar,
    poll_imu,
)


def _control_loop(
    dev,
    cfg: Config,
    act,
    controller: CarController,
    out_rows: list[dict],
    stop_event: threading.Event,
):
    try:
        for event in dev.read_loop():
            if stop_event.is_set():
                break

            updated = controller.handle_event(dev, event)
            if not updated:
                continue

            steering_us, esc_us = controller.apply_controls(act)
            row = {
                "t": time.time(),
                "steer": controller.steer,
                "throttle": controller.throttle,
                "steer_us": steering_us,
                "esc_us": esc_us,
                "l2": controller.l2,
                "r2": controller.r2,
                "src": "event",
            }
            out_rows.append(row)
    except OSError as exc:
        stop_event.set()
        if exc.errno in (errno.ENODEV, errno.EIO):
            print("Controller disconnected")
            return
        raise


def _control_heartbeat_loop(
    controller: CarController,
    out_rows: list[dict],
    stop_event: threading.Event,
    *,
    hz: float = 20.0,
):
    period = 1.0 / hz
    while not stop_event.is_set():
        t0 = time.time()
        row = {
            "t": t0,
            "steer": controller.steer,
            "throttle": controller.throttle,
            "l2": controller.l2,
            "r2": controller.r2,
            "src": "heartbeat",
        }
        out_rows.append(row)

        dt = time.time() - t0
        sleep_t = period - dt
        if sleep_t > 0:
            time.sleep(sleep_t)


def _imu_loop(
    cfg: Config,
    out_rows: list[dict],
    stop_event: threading.Event,
    *,
    hz: float = 50.0,
):
    imu = init_imu(cfg)
    last_retry = time.time()
    retry_s = 2.0

    period = 1.0 / hz
    while not stop_event.is_set():
        t0 = time.time()
        imu, data, last_retry = poll_imu(
            cfg,
            imu,
            last_retry,
            retry_s,
        )
        if data is not None:
            row = {"t": t0, "imu": data}
            out_rows.append(row)

        dt = time.time() - t0
        sleep_t = period - dt
        if sleep_t > 0:
            time.sleep(sleep_t)


def _lidar_loop(
    cfg: Config,
    lidar: LD06,
    out_rows: list[dict],
    stop_event: threading.Event,
):
    try:
        while not stop_event.is_set():
            scan = lidar.read_scan(span_deg=cfg.lidar_span_deg)
            if scan:
                row = {"t": time.time(), "scan": scan}
                out_rows.append(row)
    except Exception as exc:
        stop_event.set()
        print(f"LiDAR loop failed: {exc}")


def _write_jsonl(path: Path, rows: list[dict]):
    if not rows:
        return
    with path.open("w", encoding="utf-8") as f:
        for row in rows:
            f.write(json.dumps(row, separators=(",", ":")) + "\n")
    print(f"Saved {len(rows)} rows -> {path}")


def main():
    out_path = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("drive_log.jsonl")

    dev_path = sys.argv[2] if len(sys.argv) > 2 else None
    dev = find_device(dev_path)
    print(f"Using input device: {dev.path} ({dev.name})")

    cfg = Config()
    lidar = init_lidar(cfg, sync_to_zero=False)
    act = init_actuators(cfg)
    controller = CarController(cfg)

    stem = out_path.with_suffix("")
    lidar_path = Path(f"{stem}.lidar.jsonl")
    imu_path = Path(f"{stem}.imu.jsonl")
    ctrl_path = Path(f"{stem}.ctrl.jsonl")

    stop_event = threading.Event()

    lidar_rows: list[dict] = []
    imu_rows: list[dict] = []
    ctrl_rows: list[dict] = []

    threads = [
        threading.Thread(
            target=_control_loop,
            args=(dev, cfg, act, controller, ctrl_rows, stop_event),
            daemon=True,
        ),
        threading.Thread(
            target=_control_heartbeat_loop,
            args=(controller, ctrl_rows, stop_event),
            daemon=True,
        ),
        threading.Thread(
            target=_imu_loop,
            args=(cfg, imu_rows, stop_event),
            daemon=True,
        ),
        threading.Thread(
            target=_lidar_loop,
            args=(cfg, lidar, lidar_rows, stop_event),
            daemon=True,
        ),
    ]
    for t in threads:
        t.start()

    last_log = time.time()
    last_counts = (0, 0, 0)
    try:
        while not stop_event.is_set():
            time.sleep(0.2)

            now = time.time()
            if now - last_log >= 2.0:
                c_lidar = len(lidar_rows)
                c_imu = len(imu_rows)
                c_ctrl = len(ctrl_rows)

                dl = c_lidar - last_counts[0]
                di = c_imu - last_counts[1]
                dc = c_ctrl - last_counts[2]

                print(
                    f"lidar={c_lidar} (+{dl}/2s) "
                    f"imu={c_imu} (+{di}/2s) "
                    f"ctrl={c_ctrl} (+{dc}/2s)"
                )

                last_counts = (c_lidar, c_imu, c_ctrl)
                last_log = now
    except KeyboardInterrupt:
        pass
    finally:
        stop_event.set()
        for t in threads:
            t.join(timeout=1.0)

        act.stop()
        lidar.close()

        _write_jsonl(lidar_path, lidar_rows)
        _write_jsonl(imu_path, imu_rows)
        _write_jsonl(ctrl_path, ctrl_rows)


if __name__ == "__main__":
    main()
