"""Kịch bản chạy kiểm chứng Giai đoạn 1: Sinh đám mây điểm 3D và Hiệu chuẩn Ellipsoid Fitting.

Chạy từ thư mục gốc dự án:
    python3 -m python_sim.run_calibration_demo
"""

from __future__ import annotations

from pathlib import Path
import sys

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from python_sim.data_generator import SensorNoiseConfig, generate_calibration_cloud
from python_sim.ellipsoid_calibration import (
    apply_static_mag_calibration,
    compute_sphere_metrics,
    fit_ellipsoid_constrained,
)


def plot_calibration_results(
    m_raw: np.ndarray,
    m_cal: np.ndarray,
    reference_field_uT: float,
    output_path: Path,
) -> None:
    """Vẽ đối chứng đám mây điểm từ kế trước và sau hiệu chuẩn Ellipsoid (3D + mặt phẳng XY/XZ/YZ).

    Args:
        m_raw: Dữ liệu từ kế thô bị méo Ellipsoid, shape (N, 3) (uT).
        m_cal: Dữ liệu từ kế sau hiệu chuẩn tĩnh, shape (N, 3) (uT).
        reference_field_uT: Bán kính mặt cầu chuẩn B0 (uT).
        output_path: Đường dẫn lưu ảnh PNG.
    """
    output_path.parent.mkdir(parents=True, exist_ok=True)

    fig = plt.figure(figsize=(14, 10))

    # 1. Biểu đồ 3D
    ax3d = fig.add_subplot(2, 2, 1, projection="3d")
    ax3d.scatter(m_raw[:, 0], m_raw[:, 1], m_raw[:, 2], s=6, alpha=0.35, color="#d62728", label="Raw (Ellipsoid)")
    ax3d.scatter(m_cal[:, 0], m_cal[:, 1], m_cal[:, 2], s=6, alpha=0.55, color="#1f77b4", label="Calibrated (Sphere)")
    ax3d.set_title("3D Magnetometer Cloud (FRD, uT)")
    ax3d.set_xlabel("mx (uT)")
    ax3d.set_ylabel("my (uT)")
    ax3d.set_zlabel("mz (uT)")
    ax3d.legend(loc="upper right")

    theta = np.linspace(0.0, 2.0 * np.pi, 200)
    cx = reference_field_uT * np.cos(theta)
    cy = reference_field_uT * np.sin(theta)

    # 2. Chiếu mặt phẳng XY, XZ, YZ
    planes = [
        (2, 0, 1, "XY Plane (uT)", "mx (uT)", "my (uT)"),
        (3, 0, 2, "XZ Plane (uT)", "mx (uT)", "mz (uT)"),
        (4, 1, 2, "YZ Plane (uT)", "my (uT)", "mz (uT)"),
    ]
    for subplot_idx, i, j, title, xlabel, ylabel in planes:
        ax = fig.add_subplot(2, 2, subplot_idx)
        ax.scatter(m_raw[:, i], m_raw[:, j], s=8, alpha=0.35, color="#d62728", label="Raw")
        ax.scatter(m_cal[:, i], m_cal[:, j], s=8, alpha=0.55, color="#1f77b4", label="Calibrated")
        ax.plot(cx, cy, "k--", linewidth=1.2, label=f"Ref circle B0={reference_field_uT:.1f} uT")
        ax.set_aspect("equal", adjustable="box")
        ax.grid(True, linestyle=":", alpha=0.6)
        ax.set_title(title)
        ax.set_xlabel(xlabel)
        ax.set_ylabel(ylabel)
        ax.legend(loc="upper right", fontsize=8)

    fig.suptitle("Giai doan 1: Kiem chung Hieu chuan Ellipsoid Fitting (Hard-iron & Soft-iron)", fontsize=13)
    fig.tight_layout()
    fig.savefig(output_path, dpi=150)
    plt.close(fig)


def main() -> None:
    cfg = SensorNoiseConfig()
    dataset = generate_calibration_cloud(num_samples=1200, config=cfg, seed=42)

    result = fit_ellipsoid_constrained(
        dataset.m_raw_uT,
        reference_field_uT=dataset.reference_field_uT,
    )
    m_cal = apply_static_mag_calibration(
        dataset.m_raw_uT,
        result.hard_iron_b,
        result.soft_iron_A_inv,
    )

    metrics_raw = compute_sphere_metrics(dataset.m_raw_uT, dataset.reference_field_uT)
    metrics_cal = compute_sphere_metrics(m_cal, dataset.reference_field_uT)

    true_A_inv = np.linalg.inv(dataset.true_soft_iron_A)
    b_err_uT = float(np.linalg.norm(result.hard_iron_b - dataset.true_hard_iron_b_uT))
    A_inv_rel_err_pct = float(
        100.0 * np.linalg.norm(result.soft_iron_A_inv - true_A_inv, ord="fro") / np.linalg.norm(true_A_inv, ord="fro")
    )

    print("=== KIEM CHUNG HIEU CHUAN TINH TU KE (ELLIPSOID FITTING) ===")
    print(f"So mau 3D: {dataset.m_raw_uT.shape[0]} | B0 chuan: {dataset.reference_field_uT:.2f} uT")
    print("\n1) Khoi phuc tham so Hard-iron b (uT):")
    print(f"   - b goc (Ground Truth): {np.round(dataset.true_hard_iron_b_uT, 4)}")
    print(f"   - b uoc luong:          {np.round(result.hard_iron_b, 4)}")
    print(f"   - Sai so ||b_hat - b||: {b_err_uT:.4f} uT")

    print("\n2) Khoi phuc ma tran Soft-iron A^{-1} (khong thu nguyen):")
    print(f"   - A^-1 goc:\n{np.round(true_A_inv, 4)}")
    print(f"   - A^-1 uoc luong:\n{np.round(result.soft_iron_A_inv, 4)}")
    print(f"   - Sai so Frobenius tuong doi: {A_inv_rel_err_pct:.4f} %")

    print("\n3) Chat luong mat cau truoc va sau hieu chuan:")
    print(
        f"   - Truoc hieu chuan: mean = {metrics_raw['mean_uT']:.3f} uT, "
        f"std = {metrics_raw['std_uT']:.3f} uT, "
        f"RMSE_B0 = {metrics_raw['rmse_to_B0_uT']:.3f} uT ({metrics_raw['rel_rmse_pct']:.2f}%)"
    )
    print(
        f"   - Sau hieu chuan:   mean = {metrics_cal['mean_uT']:.3f} uT, "
        f"std = {metrics_cal['std_uT']:.3f} uT, "
        f"RMSE_B0 = {metrics_cal['rmse_to_B0_uT']:.3f} uT ({metrics_cal['rel_rmse_pct']:.2f}%)"
    )
    status = "DAT (< 2.0%)" if metrics_cal["rel_rmse_pct"] < 2.0 else "KHONG DAT (>= 2.0%)"
    print(f"   - Danh gia chi tieu de cuong (sigma_B / B0 < 2%): {status}")

    out_img = Path(__file__).resolve().parent / "outputs" / "calibration_verification.png"
    plot_calibration_results(dataset.m_raw_uT, m_cal, dataset.reference_field_uT, out_img)
    print(f"\nDa luu bieu do kiem chung tai: {out_img}")


if __name__ == "__main__":
    main()
