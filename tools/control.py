import errno
import sys
import time

from evdev import (
    InputDevice,
    InputEvent,
    ecodes,
    list_devices,
)

from actuators.pca9685 import Actuators, steer_to_us
from config import Config
from utils import clamp

EV_ABS = getattr(ecodes, "EV_ABS", 3)
ABS_X = getattr(ecodes, "ABS_X", 0)
ABS_Z = getattr(ecodes, "ABS_Z", 2)
ABS_RZ = getattr(ecodes, "ABS_RZ", 5)

_absinfo_cache: dict[tuple[str, int], tuple[int, int]] = {}


def find_device(path: str | None) -> InputDevice:
    if path:
        return InputDevice(path)

    names = ("wireless controller", "dualsense", "sony")
    exclude = ("touchpad", "motion sensors")
    for dev_path in list_devices():
        dev = InputDevice(dev_path)
        name = (dev.name or "").lower()
        if any(x in name for x in names) and not any(x in name for x in exclude):
            return dev

    raise RuntimeError("Controller not found. Provide /dev/input/eventX as arg.")


def norm_abs(dev: InputDevice, code: int, value: int) -> float:
    key = (dev.path, code)
    if key not in _absinfo_cache:
        info = dev.absinfo(code)
        if not info:
            return 0.0
        _absinfo_cache[key] = (info.min, info.max)
    min_v, max_v = _absinfo_cache.get(key)
    return (value - min_v) / max(1, max_v - min_v)


def init_actuators(cfg: Config) -> Actuators:
    act = Actuators(
        pca9685_address=cfg.pca9685_address,
        pca9685_freq_hz=cfg.pca9685_freq_hz,
        servo_channel=cfg.servo_channel,
        esc_channel=cfg.esc_channel,
        servo_center_us=cfg.servo_center_us,
        esc_neutral_us=cfg.esc_neutral_us,
    )
    act.stop()
    return act


class CarController:
    def __init__(self, cfg: Config, *, deadzone: float = 0.05, max_throttle: float | None = None):
        self.cfg = cfg
        self.max_throttle = cfg.throttle_max if max_throttle is None else max_throttle
        self.deadzone = deadzone
        self.throttle = 0.0
        self.steer = 0.0
        self.l2 = 0.0
        self.r2 = 0.0

    def handle_event(self, dev: InputDevice, event: InputEvent) -> bool:
        if event.type != EV_ABS:
            return False
        if event.code == ABS_X:
            x = norm_abs(dev, event.code, event.value) * 2.0 - 1.0
            self.steer = 0.0 if abs(x) < self.deadzone else x
            return True
        if event.code == ABS_RZ:
            self.r2 = norm_abs(dev, event.code, event.value)
            self.throttle = clamp(self.r2 - self.l2, -self.max_throttle, self.max_throttle)
            return True
        if event.code == ABS_Z:
            self.l2 = norm_abs(dev, event.code, event.value)
            self.throttle = clamp(self.r2 - self.l2, -self.max_throttle, self.max_throttle)
            return True
        return False

    def reset_controls(self):
        self.throttle = 0.0
        self.steer = 0.0
        self.l2 = 0.0
        self.r2 = 0.0

    def apply_controls(self, act: Actuators) -> tuple[int, int]:
        steering_us = steer_to_us(
            self.cfg.steer_sign * self.steer,
            self.cfg.servo_center_us,
            self.cfg.servo_left_us,
            self.cfg.servo_right_us,
        )
        esc_us = steer_to_us(
            self.cfg.esc_forward_sign * self.throttle,
            self.cfg.esc_neutral_us,
            self.cfg.esc_min_us,
            self.cfg.esc_max_us,
        )
        act.set_servo_us(steering_us)
        act.set_esc_us(esc_us)

        return steering_us, esc_us


def main():
    dev_path = sys.argv[1] if len(sys.argv) > 1 else None
    dev = find_device(dev_path)
    print(f"Using input device: {dev.path} ({dev.name})")

    cfg = Config()
    act = init_actuators(cfg)
    controller = CarController(cfg)

    try:
        for event in dev.read_loop():
            updated = controller.handle_event(dev, event)
            if not updated:
                continue

            steering_us, esc_us = controller.apply_controls(act)
            print(
                f"steer={controller.steer:.2f} throttle={controller.throttle:.2f} "
                f"steer_us={steering_us} esc_us={esc_us}"
            )
    except OSError as exc:
        if exc.errno not in (errno.ENODEV, errno.EIO):
            raise
        print("Controller disconnected")
    except KeyboardInterrupt:
        pass
    finally:
        act.stop()


if __name__ == "__main__":
    main()
