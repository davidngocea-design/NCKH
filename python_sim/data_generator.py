"""Bộ sinh dữ liệu giả lập IMU 9 trục (100 Hz) chuẩn FRD/NED cho kiểm chứng thuật toán.

Chức năng chính:
1. Sinh đám mây điểm từ trường 3D sạch nhiễu (mặt cầu chuẩn B0) -> biến dạng thành Ellipsoid
   với ma trận Soft-iron A, vector Hard-iron b biết trước và nhiễu trắng đo lường (phục vụ Giai đoạn 1).
2. Sinh chuỗi thời gian IMU 9 trục (gia tốc kế m/s^2, con quay hồi chuyển rad/s, từ kế uT)
   kèm góc Ground Truth (Roll, Pitch, Yaw) ở tần số 100 Hz cho 4 kịch bản thực nghiệm trên bàn xoay.
"""

from __future__ import annotations

from dataclasses import dataclass
import numpy as np

from python_sim.math_utils import (
    euler_rates_to_body_omega,
    euler_zyx_to_quaternion,
    euler_zyx_to_rotmat,
    wrap_angle_rad,
)

GRAVITY_MPS2 = 9.80665  # Gia tốc trọng trường tiêu chuẩn g (m/s^2)


@dataclass(frozen=True)
class SensorNoiseConfig:
    """Tham số mô hình sai số và nhiễu cho cảm biến IMU 9 trục MEMS phổ thông.

    Attributes:
        reference_field_uT: Cường độ từ trường Trái Đất địa phương B0 (uT).
        magnetic_dip_deg: Góc nghiêng từ trường địa phương delta_0 (độ, dương khi chúc xuống ở Bắc bán cầu).
        hard_iron_b_uT: Vector lệch tâm Hard-iron b (uT), shape (3,).
        soft_iron_A: Ma trận biến dạng Soft-iron A (không thứ nguyên), shape (3, 3).
        mag_noise_std_uT: Độ lệch chuẩn nhiễu trắng từ kế (uT).
        gyro_bias_radps: Thiên vị tĩnh ban đầu của Gyroscope trong hệ FRD (rad/s), shape (3,).
        gyro_noise_std_radps: Độ lệch chuẩn nhiễu trắng Gyroscope (rad/s).
        accel_noise_std_mps2: Độ lệch chuẩn nhiễu trắng gia tốc kế (m/s^2).
    """

    reference_field_uT: float = 45.0
    magnetic_dip_deg: float = 28.0
    hard_iron_b_uT: tuple[float, float, float] = (18.5, -12.3, 9.7)
    soft_iron_A: tuple[tuple[float, float, float], ...] = (
        (1.18, 0.06, -0.04),
        (0.06, 0.87, 0.05),
        (-0.04, 0.05, 1.09),
    )
    mag_noise_std_uT: float = 0.35
    gyro_bias_radps: tuple[float, float, float] = (0.012, -0.009, 0.015)
    gyro_noise_std_radps: float = 0.004
    accel_noise_std_mps2: float = 0.05


@dataclass(frozen=True)
class CalibrationCloudDataset:
    """Tập dữ liệu đám mây điểm 3D dùng kiểm chứng Giai đoạn 1 (Ellipsoid Fitting)."""

    m_true_uT: np.ndarray  # shape (N, 3), mặt cầu chuẩn bán kính B0 (uT)
    m_raw_uT: np.ndarray  # shape (N, 3), mặt Ellipsoid bị méo + nhiễu (uT)
    true_hard_iron_b_uT: np.ndarray  # shape (3,), uT
    true_soft_iron_A: np.ndarray  # shape (3, 3), không thứ nguyên
    reference_field_uT: float  # uT


@dataclass(frozen=True)
class ImuSequenceDataset:
    """Chuỗi dữ liệu IMU 9 trục ở 100 Hz kèm Ground Truth dùng kiểm chứng Giai đoạn 2."""

    time_s: np.ndarray  # (N,) thời gian (s)
    dt_s: float  # chu kỳ trích mẫu (s), mặc định 0.01 s
    euler_gt_rad: np.ndarray  # (N, 3) [roll, pitch, yaw] Ground Truth (rad)
    quat_gt: np.ndarray  # (N, 4) Quaternion Ground Truth (FRD -> NED)
    gyro_raw_radps: np.ndarray  # (N, 3) vận tốc góc đo trong hệ FRD (rad/s)
    accel_raw_mps2: np.ndarray  # (N, 3) gia tốc đo trong hệ FRD (m/s^2)
    mag_raw_uT: np.ndarray  # (N, 3) từ trường thô (có méo Ellipsoid + nhiễu cục bộ) trong hệ FRD (uT)
    mag_disturbance_uT: np.ndarray  # (N, 3) vector nhiễu từ cục bộ đã chèn (hệ NED, uT)
    config: SensorNoiseConfig


def magnetic_reference_ned(reference_field_uT: float, magnetic_dip_deg: float) -> np.ndarray:
    """Tính vector từ trường chuẩn địa phương trong hệ tọa độ NED.

    Phương trình vật lý (hệ NED: X Bắc, Y Đông, Z Xuống):
        m_N = [B0 * cos(delta_0), 0, B0 * sin(delta_0)]^T    (uT)

    Args:
        reference_field_uT: Cường độ từ trường địa phương B0 (uT).
        magnetic_dip_deg: Góc nghiêng từ delta_0 (độ).

    Returns:
        Vector từ trường chuẩn m_N trong hệ NED (uT), shape (3,).
    """
    dip_rad = np.deg2rad(magnetic_dip_deg)
    return np.array(
        [
            reference_field_uT * np.cos(dip_rad),
            0.0,
            reference_field_uT * np.sin(dip_rad),
        ],
        dtype=np.float64,
    )


def generate_calibration_cloud(
    num_samples: int = 1200,
    config: SensorNoiseConfig | None = None,
    seed: int = 42,
) -> CalibrationCloudDataset:
    """Sinh đám mây điểm 3D mô phỏng thao tác xoay cảm biến đủ mọi hướng trong vùng sạch nhiễu.

    Phương trình vật lý:
        1) Điểm lý tưởng trên mặt cầu chuẩn:
               ||m_true||_2 = B0                           (uT)
        2) Mô hình méo từ kế:
               m_raw = A * m_true + b + eta_m              (uT)
           với eta_m ~ N(0, sigma_m^2 * I_3).

    Args:
        num_samples: Số lượng mẫu 3D cần sinh (khuyến nghị >= 500).
        config: Cấu hình méo Hard-iron/Soft-iron và nhiễu cảm biến.
        seed: Hạt giống ngẫu nhiên để tái lập kết quả.

    Returns:
        CalibrationCloudDataset chứa m_true_uT, m_raw_uT và tham số gốc (A, b, B0).
    """
    cfg = config or SensorNoiseConfig()
    rng = np.random.default_rng(seed)

    # Phân bố đều các hướng trên mặt cầu đơn vị (phương pháp chuẩn hóa Gaussian 3D)
    u = rng.normal(0.0, 1.0, size=(num_samples, 3))
    u /= np.linalg.norm(u, axis=1, keepdims=True)
    m_true = cfg.reference_field_uT * u

    A = np.asarray(cfg.soft_iron_A, dtype=np.float64)
    b = np.asarray(cfg.hard_iron_b_uT, dtype=np.float64)
    noise = rng.normal(0.0, cfg.mag_noise_std_uT, size=(num_samples, 3))

    m_raw = (m_true @ A.T) + b + noise

    return CalibrationCloudDataset(
        m_true_uT=m_true,
        m_raw_uT=m_raw,
        true_hard_iron_b_uT=b,
        true_soft_iron_A=A,
        reference_field_uT=cfg.reference_field_uT,
    )


def generate_turntable_sequence(
    scenario: str = "transient_disturbance",
    duration_s: float = 40.0,
    fs_hz: float = 100.0,
    config: SensorNoiseConfig | None = None,
    seed: int = 123,
) -> ImuSequenceDataset:
    """Sinh chuỗi dữ liệu IMU 9 trục ở 100 Hz cho 4 kịch bản thực nghiệm trên bàn xoay phi từ tính.

    Phương trình vật lý đo lường (hệ thân FRD):
        - Gia tốc kế đứng yên/quay tại chỗ (đo phản lực trọng trường):
              a_B = -R_N^B(q) * [0, 0, g]^T + eta_a                   (m/s^2)
        - Con quay hồi chuyển:
              omega_B = omega_true_B + b_g + eta_g                    (rad/s)
        - Từ kế (có méo tĩnh A, b và nhiễu từ cục bộ d_N):
              m_B_clean = R_N^B(q) * (m_N + d_N)                      (uT)
              m_raw = A * m_B_clean + b + eta_m                       (uT)

    Các kịch bản hỗ trợ:
        - "static_clean": Đứng yên, sạch nhiễu từ.
        - "rotation_0_360": Xoay qua các góc chuẩn 0..360 độ trong môi trường sạch nhiễu.
        - "transient_disturbance": Đưa nguồn nhiễu từ cục bộ lại gần (12 s -> 22 s) rồi rút ra.
        - "prolonged_disturbance": Nhiễu từ cục bộ kéo dài (8 s -> 36 s) kết hợp xoay bàn xoay 90 độ.

    Args:
        scenario: Tên kịch bản kiểm chứng.
        duration_s: Tổng thời lượng mô phỏng (s).
        fs_hz: Tần số trích mẫu (Hz), chuẩn 100.0 Hz.
        config: Cấu hình nhiễu và méo cảm biến.
        seed: Hạt giống ngẫu nhiên.

    Returns:
        ImuSequenceDataset chứa chuỗi đo lường IMU 9 trục và Ground Truth.
    """
    cfg = config or SensorNoiseConfig()
    rng = np.random.default_rng(seed)

    dt = 1.0 / fs_hz
    n_steps = int(round(duration_s * fs_hz))
    time_s = np.arange(n_steps, dtype=np.float64) * dt

    # Tạo quỹ đạo góc Euler Ground Truth (Roll, Pitch, Yaw) đơn vị rad
    roll = np.zeros(n_steps, dtype=np.float64)
    pitch = np.zeros(n_steps, dtype=np.float64)
    yaw = np.zeros(n_steps, dtype=np.float64)
    droll = np.zeros(n_steps, dtype=np.float64)
    dpitch = np.zeros(n_steps, dtype=np.float64)
    dyaw = np.zeros(n_steps, dtype=np.float64)

    if scenario == "static_clean":
        pass
    elif scenario == "rotation_0_360":
        # Xoay mượt đủ 1 vòng 360 độ trong khoảng t = [4s, 34s]
        omega_z = (2.0 * np.pi) / 30.0
        active = (time_s >= 4.0) & (time_s <= 34.0)
        dyaw[active] = omega_z
        yaw = np.cumsum(dyaw) * dt
    elif scenario == "transient_disturbance":
        # Xoay chậm liên tục để dễ quan sát trôi/phục hồi Yaw khi gặp nhiễu thoáng qua
        omega_z = np.deg2rad(6.0)
        dyaw[:] = omega_z
        yaw = np.cumsum(dyaw) * dt
    elif scenario == "prolonged_disturbance":
        # Xoay bàn xoay từ 0 -> 90 độ trong giai đoạn t = [15s, 25s] khi đang có nhiễu từ kéo dài
        omega_z = (0.5 * np.pi) / 10.0
        active = (time_s >= 15.0) & (time_s <= 25.0)
        dyaw[active] = omega_z
        yaw = np.cumsum(dyaw) * dt
    else:
        raise ValueError(
            f"Kịch bản '{scenario}' không hợp lệ. Chọn một trong: "
            "'static_clean', 'rotation_0_360', 'transient_disturbance', 'prolonged_disturbance'."
        )

    # Tạo vector nhiễu từ cục bộ d_N trong hệ NED (uT)
    mag_dist = np.zeros((n_steps, 3), dtype=np.float64)
    if scenario == "transient_disturbance":
        mask = (time_s >= 12.0) & (time_s <= 22.0)
        # Xung nhiễu từ mạnh (~35 uT) làm lệch cả biên độ và góc nghiêng từ
        mag_dist[mask] = np.array([-20.0, 25.0, 15.0], dtype=np.float64)
    elif scenario == "prolonged_disturbance":
        mask = (time_s >= 8.0) & (time_s <= 36.0)
        mag_dist[mask] = np.array([15.0, -30.0, 20.0], dtype=np.float64)

    g_ned = np.array([0.0, 0.0, GRAVITY_MPS2], dtype=np.float64)
    m_ned_ref = magnetic_reference_ned(cfg.reference_field_uT, cfg.magnetic_dip_deg)
    A = np.asarray(cfg.soft_iron_A, dtype=np.float64)
    b = np.asarray(cfg.hard_iron_b_uT, dtype=np.float64)
    b_g = np.asarray(cfg.gyro_bias_radps, dtype=np.float64)

    euler_gt = np.column_stack([roll, pitch, wrap_angle_rad(yaw)])
    quat_gt = np.zeros((n_steps, 4), dtype=np.float64)
    gyro_raw = np.zeros((n_steps, 3), dtype=np.float64)
    accel_raw = np.zeros((n_steps, 3), dtype=np.float64)
    mag_raw = np.zeros((n_steps, 3), dtype=np.float64)

    for k in range(n_steps):
        R_b_to_n = euler_zyx_to_rotmat(roll[k], pitch[k], yaw[k])
        R_n_to_b = R_b_to_n.T

        quat_gt[k] = euler_zyx_to_quaternion(roll[k], pitch[k], yaw[k])
        omega_true = euler_rates_to_body_omega(roll[k], pitch[k], droll[k], dpitch[k], dyaw[k])
        gyro_raw[k] = omega_true + b_g + rng.normal(0.0, cfg.gyro_noise_std_radps, size=3)

        # Phản lực trọng trường đo bởi gia tốc kế trong hệ FRD
        accel_raw[k] = -R_n_to_b @ g_ned + rng.normal(0.0, cfg.accel_noise_std_mps2, size=3)

        # Từ trường thực + nhiễu cục bộ chiếu sang hệ FRD, sau đó áp dụng méo Ellipsoid
        m_body_true = R_n_to_b @ (m_ned_ref + mag_dist[k])
        mag_raw[k] = A @ m_body_true + b + rng.normal(0.0, cfg.mag_noise_std_uT, size=3)

    return ImuSequenceDataset(
        time_s=time_s,
        dt_s=dt,
        euler_gt_rad=euler_gt,
        quat_gt=quat_gt,
        gyro_raw_radps=gyro_raw,
        accel_raw_mps2=accel_raw,
        mag_raw_uT=mag_raw,
        mag_disturbance_uT=mag_dist,
        config=cfg,
    )
