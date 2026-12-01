"""Giai đoạn 1 & Khối 2: Hiệu chuẩn tĩnh từ kế 3 trục bằng khớp mặt bậc hai Ellipsoid có ràng buộc.

Toàn bộ phép toán ma trận và giải bài toán trị riêng tổng quát được cài đặt tường minh
bằng đại số tuyến tính cơ bản (không sử dụng thư viện hiệu chuẩn đóng gói sẵn).

Mô hình vật lý (đơn vị uT):
    m_raw = A * m_true + b + eta_m
    m_cal = A^{-1} * (m_raw - b)

Phương trình mặt bậc hai Ellipsoid tổng quát:
    m^T * M * m + n^T * m + d = 0
"""

from __future__ import annotations

from dataclasses import dataclass
import numpy as np


@dataclass(frozen=True)
class EllipsoidCalibrationResult:
    """Kết quả hiệu chuẩn tĩnh từ kế 3 trục.

    Attributes:
        hard_iron_b: Vector bù Hard-iron b, shape (3,), đơn vị uT.
        soft_iron_A_inv: Ma trận bù Soft-iron A^{-1} đối xứng xác định dương, shape (3, 3) (không thứ nguyên).
        reference_field_uT: Cường độ từ trường chuẩn địa phương B0 đã dùng để chuẩn hóa (uT).
        M: Ma trận bậc hai M đối xứng xác định dương trong phương trình m^T M m + n^T m + d = 0.
        n: Vector bậc nhất n, shape (3,).
        d: Hằng số tự do d.
    """

    hard_iron_b: np.ndarray
    soft_iron_A_inv: np.ndarray
    reference_field_uT: float
    M: np.ndarray
    n: np.ndarray
    d: float


def fit_ellipsoid_constrained(
    m_raw: np.ndarray,
    reference_field_uT: float = 45.0,
) -> EllipsoidCalibrationResult:
    """Giải bài toán khớp mặt bậc hai Ellipsoid có ràng buộc (Li & Griffiths) để tìm b và A^{-1}.

    Phương trình toán học:
        1) Dạng mặt bậc hai:
               a*x^2 + b*y^2 + c*z^2 + 2*f*y*z + 2*g*x*z + 2*h*x*y + 2*p*x + 2*q*y + 2*r*z + d = 0
           tương đương: m^T * M * m + n^T * m + d = 0.
        2) Ràng buộc đặc trưng Ellipsoid (k = 4):
               4*J - I^2 = v1^T * C1 * v1 = 1
           với I = a + b + c, J = a*b + b*c + a*c - f^2 - g^2 - h^2.
        3) Tối thiểu hóa ||D^T * v||_2^2 đưa về bài toán trị riêng thu gọn:
               C1^{-1} * (S11 - S12 * S22^{-1} * S12^T) * v1 = lambda * v1
           chọn vector riêng ứng với giá trị riêng thực dương duy nhất.
        4) Trích xuất tham số hiệu chuẩn:
               b = -0.5 * M^{-1} * n                       (uT)
               s = b^T * M * b - d                         (uT^2, s > 0)
               A^{-1} = (B0 / sqrt(s)) * M^{1/2}           (không thứ nguyên)
           trong đó M^{1/2} = V * Lambda^{1/2} * V^T.

    Args:
        m_raw: Đám mây điểm từ trường thô 3D trong hệ FRD, shape (N, 3) với N >= 10, đơn vị uT.
        reference_field_uT: Cường độ từ trường Trái Đất chuẩn B0 tại vị trí đo (uT), mặc định 45.0 uT.

    Returns:
        EllipsoidCalibrationResult chứa vector b (uT) và ma trận A^{-1} (không thứ nguyên).
    """
    data = np.asarray(m_raw, dtype=np.float64)
    if data.ndim != 2 or data.shape[1] != 3:
        raise ValueError(f"m_raw phải có kích thước (N, 3), nhận được {data.shape}.")
    if data.shape[0] < 10:
        raise ValueError("Cần ít nhất 10 mẫu 3D phân bố đều để khớp mặt Ellipsoid.")
    if reference_field_uT <= 0.0:
        raise ValueError("reference_field_uT (B0) phải lớn hơn 0 uT.")

    # Dịch chuyển tâm dữ liệu về gốc để tăng ổn định số học khi tính ma trận tán xạ S
    shift = np.mean(data, axis=0)
    scale = float(np.mean(np.linalg.norm(data - shift, axis=1)))
    if scale <= 0.0:
        raise ValueError("Dữ liệu từ kế suy biến (tất cả điểm trùng nhau).")

    pts = (data - shift) / scale
    x, y, z = pts[:, 0], pts[:, 1], pts[:, 2]

    # Ma trận thiết kế D1 (6 x N) cho phần bậc hai và D2 (4 x N) cho phần tuyến tính + hằng số
    D1 = np.vstack([x * x, y * y, z * z, 2.0 * y * z, 2.0 * x * z, 2.0 * x * y])
    D2 = np.vstack([2.0 * x, 2.0 * y, 2.0 * z, np.ones_like(x)])

    # Các khối của ma trận tán xạ S = D * D^T
    S11 = D1 @ D1.T
    S12 = D1 @ D2.T
    S22 = D2 @ D2.T

    # Ma trận ràng buộc C1 ứng với 4*J - I^2 = v1^T * C1 * v1
    C1 = np.array(
        [
            [-1.0, 1.0, 1.0, 0.0, 0.0, 0.0],
            [1.0, -1.0, 1.0, 0.0, 0.0, 0.0],
            [1.0, 1.0, -1.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, -4.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 0.0, -4.0, 0.0],
            [0.0, 0.0, 0.0, 0.0, 0.0, -4.0],
        ],
        dtype=np.float64,
    )

    # Giải phương trình chuẩn hóa: S12^T * v1 + S22 * v2 = 0 => v2 = -S22^{-1} * S12^T * v1
    S22_inv_S12T = np.linalg.solve(S22, S12.T)
    M_schur = S11 - S12 @ S22_inv_S12T
    M_eig = np.linalg.solve(C1, M_schur)

    eigvals, eigvecs = np.linalg.eig(M_eig)
    # Chọn vector riêng thực ứng với giá trị riêng thực dương duy nhất thỏa v1^T * C1 * v1 > 0
    real_mask = np.abs(eigvals.imag) < 1e-8
    candidates = np.where(real_mask)[0]
    if candidates.size == 0:
        raise RuntimeError("Không tìm thấy nghiệm thực cho bài toán khớp Ellipsoid.")

    best_idx = None
    best_constraint_val = -np.inf
    for idx in candidates:
        v1_cand = eigvecs[:, idx].real
        c_val = float(v1_cand.T @ C1 @ v1_cand)
        if eigvals[idx].real > 0.0 and c_val > best_constraint_val:
            best_constraint_val = c_val
            best_idx = idx

    if best_idx is None:
        # Dự phòng: chọn nghiệm có v1^T * C1 * v1 lớn nhất
        best_idx = int(candidates[np.argmax([float(eigvecs[:, i].real.T @ C1 @ eigvecs[:, i].real) for i in candidates])])

    v1 = eigvecs[:, best_idx].real
    v2 = -S22_inv_S12T @ v1

    # Khôi phục ma trận M_norm, n_norm, d_norm trong tọa độ đã chuẩn hóa
    a, b_coef, c, f, g, h = v1
    p, q, r, d_norm = v2
    M_norm = np.array(
        [
            [a, h, g],
            [h, b_coef, f],
            [g, f, c],
        ],
        dtype=np.float64,
    )
    n_norm = np.array([2.0 * p, 2.0 * q, 2.0 * r], dtype=np.float64)

    # Đảm bảo M_norm xác định dương (nếu dấu tổng thể bị đảo, đổi dấu toàn bộ phương trình)
    if np.trace(M_norm) < 0.0:
        M_norm = -M_norm
        n_norm = -n_norm
        d_norm = -d_norm

    # Biến đổi ngược về tọa độ vật lý gốc (uT):
    # u = (m - shift) / scale => u^T M_norm u + n_norm^T u + d_norm = 0
    # <=> m^T (M_norm / scale^2) m + (n_norm/scale - 2*M_norm*shift/scale^2)^T m
    #     + (shift^T M_norm shift / scale^2 - n_norm^T shift / scale + d_norm) = 0
    M = M_norm / (scale * scale)
    M = 0.5 * (M + M.T)  # Ép đối xứng chính xác
    n = n_norm / scale - 2.0 * (M @ shift)
    d = float(shift.T @ M @ shift - (n_norm @ shift) / scale + d_norm)

    # Kiểm tra xác định dương của M và trích xuất b, A^{-1}
    evals, evecs = np.linalg.eigh(M)
    if np.any(evals <= 0.0):
        raise RuntimeError(f"Ma trận M không xác định dương (trị riêng: {evals}). Kiểm tra phân bố dữ liệu đầu vào.")

    hard_iron_b = -0.5 * np.linalg.solve(M, n)
    s_scalar = float(hard_iron_b.T @ M @ hard_iron_b - d)
    if s_scalar <= 0.0:
        raise RuntimeError(f"Tham số chuẩn hóa s = b^T M b - d = {s_scalar} <= 0 (không phải mặt Ellipsoid thực).")

    # Căn bậc hai đối xứng xác định dương: M^{1/2} = V * diag(sqrt(lambda)) * V^T
    M_sqrt = evecs @ np.diag(np.sqrt(evals)) @ evecs.T
    soft_iron_A_inv = (reference_field_uT / np.sqrt(s_scalar)) * M_sqrt

    return EllipsoidCalibrationResult(
        hard_iron_b=hard_iron_b,
        soft_iron_A_inv=soft_iron_A_inv,
        reference_field_uT=float(reference_field_uT),
        M=M,
        n=n,
        d=d,
    )


def apply_static_mag_calibration(
    m_raw: np.ndarray,
    hard_iron_b: np.ndarray,
    soft_iron_A_inv: np.ndarray,
) -> np.ndarray:
    """Khối 2 (Thời gian thực): Áp dụng hiệu chuẩn hình học tĩnh cho phép đo từ kế.

    Phương trình vật lý (đơn vị uT):
        m_cal = A^{-1} * (m_raw - b)

    Args:
        m_raw: Vector từ trường thô shape (3,) hoặc mảng (N, 3) trong hệ FRD (uT).
        hard_iron_b: Vector bù Hard-iron b, shape (3,) (uT).
        soft_iron_A_inv: Ma trận bù Soft-iron A^{-1}, shape (3, 3) (không thứ nguyên).

    Returns:
        Từ trường đã hiệu chuẩn m_cal có cùng shape với m_raw, đơn vị uT.
    """
    m_arr = np.asarray(m_raw, dtype=np.float64)
    b = np.asarray(hard_iron_b, dtype=np.float64)
    A_inv = np.asarray(soft_iron_A_inv, dtype=np.float64)

    if m_arr.ndim == 1:
        return A_inv @ (m_arr - b)
    if m_arr.ndim == 2 and m_arr.shape[1] == 3:
        return (m_arr - b) @ A_inv.T
    raise ValueError(f"m_raw phải có shape (3,) hoặc (N, 3), nhận được {m_arr.shape}.")


def compute_sphere_metrics(m_samples: np.ndarray, reference_field_uT: float) -> dict[str, float]:
    """Đánh giá mức độ hội tụ về mặt cầu chuẩn bán kính B0 của đám mây điểm từ kế.

    Phương trình thống kê:
        r_i = ||m_i||_2                                (uT)
        mean_r = (1/N) * sum(r_i)                      (uT)
        sigma_B = sqrt((1/N) * sum((r_i - B0)^2))      (uT)
        rel_std_pct = (sigma_B / B0) * 100             (%)

    Args:
        m_samples: Mảng điểm từ trường 3D shape (N, 3), đơn vị uT.
        reference_field_uT: Cường độ từ trường chuẩn B0 (uT).

    Returns:
        Từ điển các chỉ số: mean_uT, std_uT, rmse_to_B0_uT, rel_rmse_pct, min_uT, max_uT.
    """
    radii = np.linalg.norm(np.asarray(m_samples, dtype=np.float64), axis=1)
    rmse_to_b0 = float(np.sqrt(np.mean((radii - reference_field_uT) ** 2)))
    return {
        "mean_uT": float(np.mean(radii)),
        "std_uT": float(np.std(radii)),
        "rmse_to_B0_uT": rmse_to_b0,
        "rel_rmse_pct": float(100.0 * rmse_to_b0 / reference_field_uT),
        "min_uT": float(np.min(radii)),
        "max_uT": float(np.max(radii)),
    }
