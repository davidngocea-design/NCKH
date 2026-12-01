"""Unit tests cho math_utils, data_generator và ellipsoid_calibration."""

from __future__ import annotations

import numpy as np

from python_sim.data_generator import (
    GRAVITY_MPS2,
    SensorNoiseConfig,
    generate_calibration_cloud,
    generate_turntable_sequence,
)
from python_sim.ellipsoid_calibration import (
    apply_static_mag_calibration,
    compute_sphere_metrics,
    fit_ellipsoid_constrained,
)
from python_sim.math_utils import (
    euler_zyx_to_quaternion,
    euler_zyx_to_rotmat,
    quaternion_to_rotmat,
)


def test_quaternion_rotmat_consistency() -> None:
    """Kiểm tra nhất quán giữa euler_zyx_to_rotmat và quaternion_to_rotmat."""
    roll, pitch, yaw = np.deg2rad([15.0, -22.5, 110.0])
    R_euler = euler_zyx_to_rotmat(roll, pitch, yaw)
    q = euler_zyx_to_quaternion(roll, pitch, yaw)
    R_quat = quaternion_to_rotmat(q)

    np.testing.assert_allclose(R_euler, R_quat, atol=1e-12)
    np.testing.assert_allclose(R_euler @ R_euler.T, np.eye(3), atol=1e-12)
    assert np.isclose(np.linalg.det(R_euler), 1.0, atol=1e-12)


def test_ellipsoid_fit_exact_noiseless() -> None:
    """Không nhiễu trắng: phải khôi phục chính xác b và A^{-1} tới độ chính xác số học."""
    cfg = SensorNoiseConfig(mag_noise_std_uT=0.0)
    ds = generate_calibration_cloud(num_samples=500, config=cfg, seed=7)
    res = fit_ellipsoid_constrained(ds.m_raw_uT, reference_field_uT=ds.reference_field_uT)

    true_A_inv = np.linalg.inv(ds.true_soft_iron_A)
    np.testing.assert_allclose(res.hard_iron_b, ds.true_hard_iron_b_uT, atol=1e-9)
    np.testing.assert_allclose(res.soft_iron_A_inv, true_A_inv, atol=1e-9)

    m_cal = apply_static_mag_calibration(ds.m_raw_uT, res.hard_iron_b, res.soft_iron_A_inv)
    metrics = compute_sphere_metrics(m_cal, ds.reference_field_uT)
    assert metrics["rel_rmse_pct"] < 1e-8


def test_ellipsoid_fit_noisy_meets_spec() -> None:
    """Có nhiễu trắng MEMS thực tế: sai số hình cầu sau hiệu chuẩn phải < 2% (theo đề cương)."""
    cfg = SensorNoiseConfig()
    ds = generate_calibration_cloud(num_samples=1200, config=cfg, seed=42)
    res = fit_ellipsoid_constrained(ds.m_raw_uT, reference_field_uT=ds.reference_field_uT)
    m_cal = apply_static_mag_calibration(ds.m_raw_uT, res.hard_iron_b, res.soft_iron_A_inv)
    metrics = compute_sphere_metrics(m_cal, ds.reference_field_uT)

    assert metrics["rel_rmse_pct"] < 2.0
    assert np.linalg.norm(res.hard_iron_b - ds.true_hard_iron_b_uT) < 0.25


def test_turntable_frd_ned_convention() -> None:
    """Kiểm tra quy ước FRD/NED ở trạng thái tĩnh không nhiễu: gia tốc kế đo [0, 0, -g] m/s^2."""
    cfg = SensorNoiseConfig(
        accel_noise_std_mps2=0.0,
        gyro_noise_std_radps=0.0,
        mag_noise_std_uT=0.0,
    )
    seq = generate_turntable_sequence(scenario="static_clean", duration_s=1.0, fs_hz=100.0, config=cfg, seed=1)
    assert seq.dt_s == 0.01
    assert seq.accel_raw_mps2.shape == (100, 3)
    np.testing.assert_allclose(seq.accel_raw_mps2[0], [0.0, 0.0, -GRAVITY_MPS2], atol=1e-12)
