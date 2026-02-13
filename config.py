from dataclasses import dataclass


@dataclass
class Config:
    # ===== LiDAR =====
    lidar_port: str = "/dev/ttyS0"
    lidar_baud: int = 230400
    lidar_span_deg: float = 360.0

    # ===== IMU =====
    imu_yaw_sign: int = -1
    imu_gyro_units: str = "auto"  # "rad/s" / "deg/s" / "auto"

    # ===== PCA9685 / I2C =====
    pca9685_address: int = 0x40
    pca9685_freq_hz: int = 50

    # PCA channels
    esc_channel: int = 0
    servo_channel: int = 1

    # ===== Servo calibration (microseconds) =====
    steer_sign: int = 1
    servo_center_us: int = 1500
    servo_left_us: int = 1230
    servo_right_us: int = 1700

    # ===== ESC calibration (microseconds) =====
    esc_forward_sign: int = -1
    esc_neutral_us: int = 1500
    esc_min_us: int = 1000
    esc_max_us: int = 2000
    esc_neutral_pulse_s: float = 0.10

    # ===== Loops =====
    telemetry_hz: float = 15.0
    control_hz: float = 30.0

    # ===== Geometry / sectors (degrees) =====
    # Assumption: LiDAR angles 0..360, with 0° pointing forward.
    angle_offset_deg: float = 90.0
    left_sector_deg: tuple = (50, 80)
    right_sector_deg: tuple = (280, 310)
    front_sector_deg: tuple = (330, 30)

    # ===== Filtering / ROI =====
    dist_min_m: float = 0.20
    dist_max_m: float = 4.00
    front_min_points: int = 4
    front_percentile: float = 5.0
    front_x_min_m: float = 0.25

    # ===== Front/turn behavior =====
    emergency_front_m: float = 0.25
    front_trigger_m: float = 1.60
    front_turn_steer: float = 0.95

    # ===== Throttle settings =====
    throttle_base: float = 0.14
    throttle_min: float = 0.075
    throttle_max: float = 0.30
    throttle_steer_penalty: float = 0.08  # throttle -= penalty*abs(steer)
    throttle_curve_exp: float = 1.5
    throttle_front_penalty: float = 0.05

    # ===== Map/trail =====
    downsample_points: int = 180

    # ===== Safety / dropouts =====
    # If scan_ts is too old -> DISARM
    lidar_timeout_s: float = 0.6
    imu_timeout_s: float = 1.0
