import serial
import time

# LDROBOT LD06 common frame:
# Header: 0x54 0x2C
# Total length: 47 bytes
# [0]  0x54
# [1]  0x2C
# [2:4] speed (uint16)
# [4:6] start_angle (uint16, 0.01 deg)
# [6:42] 12 points * 3 bytes: dist(uint16 mm) + intensity(uint8)
# [42:44] end_angle (uint16, 0.01 deg)
# [44:46] timestamp (uint16)
# [46] crc8
#
# If your device uses a different format, we adjust here.

CRC8_TABLE = [
    0x00,0x4d,0x9a,0xd7,0x79,0x34,0xe3,0xae,0xf2,0xbf,0x68,0x25,0x8b,0xc6,0x11,0x5c,
    0xa9,0xe4,0x33,0x7e,0xd0,0x9d,0x4a,0x07,0x5b,0x16,0xc1,0x8c,0x22,0x6f,0xb8,0xf5,
    0x1f,0x52,0x85,0xc8,0x66,0x2b,0xfc,0xb1,0xed,0xa0,0x77,0x3a,0x94,0xd9,0x0e,0x43,
    0xb6,0xfb,0x2c,0x61,0xcf,0x82,0x55,0x18,0x44,0x09,0xde,0x93,0x3d,0x70,0xa7,0xea,
    0x3e,0x73,0xa4,0xe9,0x47,0x0a,0xdd,0x90,0xcc,0x81,0x56,0x1b,0xb5,0xf8,0x2f,0x62,
    0x97,0xda,0x0d,0x40,0xee,0xa3,0x74,0x39,0x65,0x28,0xff,0xb2,0x1c,0x51,0x86,0xcb,
    0x21,0x6c,0xbb,0xf6,0x58,0x15,0xc2,0x8f,0xd3,0x9e,0x49,0x04,0xaa,0xe7,0x30,0x7d,
    0x88,0xc5,0x12,0x5f,0xf1,0xbc,0x6b,0x26,0x7a,0x37,0xe0,0xad,0x03,0x4e,0x99,0xd4,
    0x7c,0x31,0xe6,0xab,0x05,0x48,0x9f,0xd2,0x8e,0xc3,0x14,0x59,0xf7,0xba,0x6d,0x20,
    0xd5,0x98,0x4f,0x02,0xac,0xe1,0x36,0x7b,0x27,0x6a,0xbd,0xf0,0x5e,0x13,0xc4,0x89,
    0x63,0x2e,0xf9,0xb4,0x1a,0x57,0x80,0xcd,0x91,0xdc,0x0b,0x46,0xe8,0xa5,0x72,0x3f,
    0xca,0x87,0x50,0x1d,0xb3,0xfe,0x29,0x64,0x38,0x75,0xa2,0xef,0x41,0x0c,0xdb,0x96,
    0x42,0x0f,0xd8,0x95,0x3b,0x76,0xa1,0xec,0xb0,0xfd,0x2a,0x67,0xc9,0x84,0x53,0x1e,
    0xeb,0xa6,0x71,0x3c,0x92,0xdf,0x08,0x45,0x19,0x54,0x83,0xce,0x60,0x2d,0xfa,0xb7,
    0x5d,0x10,0xc7,0x8a,0x24,0x69,0xbe,0xf3,0xaf,0xe2,0x35,0x78,0xd6,0x9b,0x4c,0x01,
    0xf4,0xb9,0x6e,0x23,0x8d,0xc0,0x17,0x5a,0x06,0x4b,0x9c,0xd1,0x7f,0x32,0xe5,0xa8
]


def crc8(data: bytes) -> int:
    c = 0
    for b in data:
        c = CRC8_TABLE[(c ^ b) & 0xFF]
    return c & 0xFF


class LD06:
    FRAME_LEN = 47
    H0 = 0x54
    H1 = 0x2C

    def __init__(self, port: str, baud: int, *, offset_deg: float = 0.0, sync_to_zero: bool = False):
        self.ser = serial.Serial(port, baudrate=baud, timeout=0.2)
        self.offset_deg: float = offset_deg
        self.sync_to_zero = sync_to_zero
        self._sync_frame: bytes | None = None

        self.frames_ok = 0
        self.frames_crc_fail = 0
        self.crc_fail_streak = 0
        self.no_frame_streak = 0
        self.empty_scan_streak = 0
        self.last_warn_t = 0.0
        self.last_frame_t = 0.0

    def _warn(self, msg: str, now: float) -> None:
        if now - self.last_warn_t < 1.0:
            return
        print(f"LD06: {msg}")
        self.last_warn_t = now

    def set_nonblocking(self):
        self.ser.timeout = 0

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass

    def _read_frame(self) -> bytes | None:
        while True:
            b = self.ser.read(1)
            if not b:
                self.no_frame_streak += 1
                return None
            if b[0] != self.H0:
                continue

            b2 = self.ser.read(1)
            if not b2:
                self.no_frame_streak += 1
                return None
            if b2[0] != self.H1:
                continue

            rest = self.ser.read(self.FRAME_LEN - 2)
            if len(rest) != self.FRAME_LEN - 2:
                self.no_frame_streak += 1
                return None

            frame = bytes([self.H0, self.H1]) + rest
            if crc8(frame[:-1]) != frame[-1]:
                self.frames_crc_fail += 1
                self.crc_fail_streak += 1
                continue

            self.frames_ok += 1
            self.crc_fail_streak = 0
            self.no_frame_streak = 0
            self.last_frame_t = time.time()

            return frame

    def _parse_frame(self, frame: bytes) -> list[tuple[float, float]]:
        if len(frame) != self.FRAME_LEN:
            return []
        start_ang = int.from_bytes(frame[4:6], "little") / 100.0

        pts = []
        offset = 6
        for _ in range(12):
            dist_mm = int.from_bytes(frame[offset:offset+2], "little")
            intensity = frame[offset+2]
            offset += 3
            pts.append((dist_mm, intensity))

        end_ang = int.from_bytes(frame[offset:offset+2], "little") / 100.0

        ang_diff = (end_ang - start_ang)
        if ang_diff < -180:
            ang_diff += 360
        elif ang_diff > 180:
            ang_diff -= 360

        out = []
        for i, (dist_mm, _intensity) in enumerate(pts):
            a = (start_ang + ang_diff * (i / 11.0) + self.offset_deg) % 360.0
            d_m = dist_mm / 1000.0
            out.append((a, d_m))
        return out

    def _sync_to_zero(self, max_frames: int = 120) -> None:
        sync_window = 5.0
        for _ in range(max_frames):
            fr = self._read_frame()
            if fr is None:
                break

            start_ang = (int.from_bytes(fr[4:6], "little") / 100.0 + self.offset_deg) % 360.0
            if start_ang <= sync_window:
                self.sync_to_zero = False
                self._sync_frame = fr
                return

    def read_scan(
        self,
        max_frames: int = 60,
        span_deg: float = 360.0,
    ) -> list[tuple[float, float]]:
        scan: list[tuple[float, float]] = []
        if self.sync_to_zero:
            self._sync_to_zero()

        last_ang = None
        total_span = 0.0
        for _ in range(max_frames):
            if self._sync_frame is not None:
                fr, self._sync_frame = self._sync_frame, None
            else:
                fr = self._read_frame()
            if fr is None:
                break

            pts = self._parse_frame(fr)
            for a, d in pts:
                if last_ang is not None:
                    delta = a - last_ang
                    if delta < -180.0:
                        delta += 360.0
                    elif delta > 180.0:
                        delta -= 360.0
                    total_span += delta
                last_ang = a

                scan.append((a, d))
                if abs(total_span) >= span_deg:
                    break
            else:
                continue
            break

        scan.sort(key=lambda x: x[0])
        if not scan:
            self.empty_scan_streak += 1
        else:
            self.empty_scan_streak = 0

        now = time.time()
        if self.no_frame_streak >= 5:
            self._warn(f"no frames for {self.no_frame_streak} reads", now)
        if self.crc_fail_streak >= 3:
            self._warn(f"crc fail streak {self.crc_fail_streak}", now)
        if self.empty_scan_streak >= 3:
            self._warn(f"empty scan streak {self.empty_scan_streak}", now)

        return scan


if __name__ == "__main__":
    lidar = LD06("/dev/ttyS0", 230400)
    try:
        while True:
            scan = lidar.read_scan()
            print(str(scan)[:200])
    except KeyboardInterrupt:
        pass
    finally:
        lidar.close()
