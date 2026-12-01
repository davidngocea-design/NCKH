"""Các phép toán hình học 3D tường minh cho hệ tọa độ FRD (Body) và NED (World).

Quy ước bắt buộc (theo docs/PROJECT_SPEC.md):
- Body Frame {B}: FRD (X: Forward / vạch 0 độ, Y: Right, Z: Down).
- World Frame {N}: NED (X: Bắc từ trường, Y: Đông, Z: Down theo trọng trường).
- Quaternion đơn vị Hamilton: q = [qw, qx, qy, qz]^T biểu diễn phép quay từ {B} sang {N}:
      v_N = R_B^N(q) * v_B
      v_B = R_N^B(q) * v_N = (R_B^N(q))^T * v_N
- Góc Euler nội tại theo thứ tự Z-Y-X: Yaw (psi), Pitch (theta), Roll (phi), đơn vị rad.
"""

from __future__ import annotations

import numpy as np


def normalize_quaternion(q: np.ndarray) -> np.ndarray:
    """Chuẩn hóa Quaternion về độ dài đơn vị và giữ thành phần vô hướng không âm.

    Phương trình vật lý / toán học:
        q_unit = q / ||q||_2, với ||q||_2 = sqrt(qw^2 + qx^2 + qy^2 + qz^2)

    Args:
        q: Vector Quaternion [qw, qx, qy, qz]^T (không thứ nguyên), shape (4,).

    Returns:
        Quaternion đơn vị shape (4,) (không thứ nguyên) có qw >= 0.
    """
    q = np.asarray(q, dtype=np.float64)
    norm = np.linalg.norm(q)
    if norm <= 0.0:
        raise ValueError("Quaternion có chuẩn bằng 0, không thể chuẩn hóa.")
    q_unit = q / norm
    if q_unit[0] < 0.0:
        q_unit = -q_unit
    return q_unit


def euler_zyx_to_rotmat(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Chuyển đổi góc Euler Z-Y-X (Roll, Pitch, Yaw) sang ma trận quay R_B^N (FRD -> NED).

    Phương trình toán học:
        R_B^N = R_z(yaw) * R_y(pitch) * R_x(roll)

    Args:
        roll: Góc nghiêng ngang phi quanh trục X (rad).
        pitch: Góc chúc ngóc theta quanh trục Y (rad).
        yaw: Góc hướng psi quanh trục Z (rad).

    Returns:
        Ma trận quay trực giao R_B^N thuộc SO(3), shape (3, 3) (không thứ nguyên).
    """
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)

    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=np.float64,
    )


def euler_zyx_to_quaternion(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Chuyển đổi góc Euler Z-Y-X sang Quaternion đơn vị q = [qw, qx, qy, qz]^T (FRD -> NED).

    Phương trình toán học:
        q = q_z(yaw) (x) q_y(pitch) (x) q_x(roll)

    Args:
        roll: Góc Roll phi (rad).
        pitch: Góc Pitch theta (rad).
        yaw: Góc Yaw psi (rad).

    Returns:
        Quaternion đơn vị shape (4,) (không thứ nguyên).
    """
    cr, sr = np.cos(0.5 * roll), np.sin(0.5 * roll)
    cp, sp = np.cos(0.5 * pitch), np.sin(0.5 * pitch)
    cy, sy = np.cos(0.5 * yaw), np.sin(0.5 * yaw)

    q = np.array(
        [
            cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
        ],
        dtype=np.float64,
    )
    return normalize_quaternion(q)


def quaternion_to_rotmat(q: np.ndarray) -> np.ndarray:
    """Chuyển đổi Quaternion đơn vị sang ma trận quay R_B^N (FRD -> NED).

    Phương trình toán học:
        R_B^N(q) = (qw^2 - ||qv||^2) * I_3 + 2 * qv * qv^T + 2 * qw * [qv]_x

    Args:
        q: Quaternion đơn vị [qw, qx, qy, qz]^T (không thứ nguyên), shape (4,).

    Returns:
        Ma trận quay R_B^N thuộc SO(3), shape (3, 3) (không thứ nguyên).
    """
    qw, qx, qy, qz = normalize_quaternion(q)
    return np.array(
        [
            [1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qw * qz), 2.0 * (qx * qz + qw * qy)],
            [2.0 * (qx * qy + qw * qz), 1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qw * qx)],
            [2.0 * (qx * qz - qw * qy), 2.0 * (qy * qz + qw * qx), 1.0 - 2.0 * (qx * qx + qy * qy)],
        ],
        dtype=np.float64,
    )


def euler_rates_to_body_omega(
    roll: float,
    pitch: float,
    droll: float,
    dpitch: float,
    dyaw: float,
) -> np.ndarray:
    """Quy đổi tốc độ biến thiên góc Euler Z-Y-X sang vận tốc góc trong hệ thân FRD.

    Phương trình động học Euler:
        omega_B = [1,        0,         -sin(theta)] [dphi/dt  ]
                  [0,  cos(phi),  sin(phi)*cos(theta)] [dtheta/dt]
                  [0, -sin(phi),  cos(phi)*cos(theta)] [dpsi/dt  ]

    Args:
        roll: Góc Roll phi (rad).
        pitch: Góc Pitch theta (rad).
        droll: Đạo hàm góc Roll dphi/dt (rad/s).
        dpitch: Đạo hàm góc Pitch dtheta/dt (rad/s).
        dyaw: Đạo hàm góc Yaw dpsi/dt (rad/s).

    Returns:
        Vector vận tốc góc omega_B = [wx, wy, wz]^T trong hệ FRD (rad/s), shape (3,).
    """
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)

    wx = droll - sp * dyaw
    wy = cr * dpitch + sr * cp * dyaw
    wz = -sr * dpitch + cr * cp * dyaw
    return np.array([wx, wy, wz], dtype=np.float64)


def wrap_angle_rad(angle: np.ndarray | float) -> np.ndarray | float:
    """Đưa góc (rad) về khoảng [-pi, pi).

    Phương trình toán học:
        angle_wrapped = (angle + pi) mod (2*pi) - pi

    Args:
        angle: Góc đầu vào (rad).

    Returns:
        Góc đã chuẩn hóa trong [-pi, pi) (rad).
    """
    return (angle + np.pi) % (2.0 * np.pi) - np.pi
