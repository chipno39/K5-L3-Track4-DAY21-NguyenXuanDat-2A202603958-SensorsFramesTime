"""Stretch ST3: RMS tái chiếu thấp chưa chắc calibration đúng.

Mô phỏng hiệu chuẩn camera pinhole (f, cx, cy, k1) bằng bàn cờ 9×6 trên ảnh 1280×720 theo hai chế độ chụp:
  1. center_only: bàn cờ chỉ nằm ở vùng giữa ảnh, góc nghiêng nhỏ (≤ 12°).
  2. full_coverage: bàn cờ phủ đều cả trung tâm, rìa và 4 góc ảnh, có góc nghiêng đa dạng (15°–35°).

Dùng tối ưu phi tuyến Levenberg–Marquardt (thuần NumPy, không cần OpenCV/SciPy) lặp qua 12 lượt Monte Carlo
với nhiễu phát hiện góc bàn cờ σ = 0,3 px để so sánh:
  - RMS tái chiếu trên tập ảnh hiệu chuẩn (train_rms_px),
  - Sai số tiêu cự |f_est − f_true| (px và %),
  - Sai số méo xuyên tâm |k1_est − k1_true|,
  - RMS tái chiếu ngoài mẫu trên lưới điểm phủ toàn ảnh (test_rms_full_px).

Chạy từ thư mục gốc repo:
    python stretch/calib_coverage.py
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

LAB = Path(__file__).resolve().parents[1]
if str(LAB) not in sys.path:
    sys.path.insert(0, str(LAB))

from lib.io import write_json

W, H = 1280.0, 720.0
F_TRUE = 800.0
CX_TRUE = 640.0
CY_TRUE = 360.0
K1_TRUE = -0.15


def rodrigues(rvec: np.ndarray) -> np.ndarray:
    """Biến đổi vector trục-góc (3,) sang ma trận xoay SO(3) (3, 3)."""
    theta = float(np.linalg.norm(rvec))
    if theta < 1e-12:
        return np.eye(3, dtype=float)
    k = rvec / theta
    K = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]], dtype=float)
    return np.eye(3, dtype=float) + np.sin(theta) * K + (1.0 - np.cos(theta)) * (K @ K)


def make_board_points(nx: int = 8, ny: int = 6, square_m: float = 0.06) -> np.ndarray:
    """Tạo (nx*ny, 3) toạ độ góc bàn cờ trên mặt phẳng Z = 0, tâm ở (0, 0, 0)."""
    xs = (np.arange(nx) - 0.5 * (nx - 1)) * square_m
    ys = (np.arange(ny) - 0.5 * (ny - 1)) * square_m
    gx, gy = np.meshgrid(xs, ys)
    return np.column_stack([gx.ravel(), gy.ravel(), np.zeros(gx.size, dtype=float)])


def project_distorted(P_board: np.ndarray, rvec: np.ndarray, tvec: np.ndarray,
                      f: float, cx: float, cy: float, k1: float) -> np.ndarray:
    """Chiếu góc bàn cờ lên pixel với mô hình pinhole + méo xuyên tâm bậc 1 (k1)."""
    R = rodrigues(rvec)
    P_C = P_board @ R.T + tvec
    x = P_C[:, 0] / P_C[:, 2]
    y = P_C[:, 1] / P_C[:, 2]
    r2 = x * x + y * y
    scale = 1.0 + k1 * r2
    u = f * (x * scale) + cx
    v = f * (y * scale) + cy
    return np.column_stack([u, v])


def sample_views(mode: str, n_views: int, board: np.ndarray, rng: np.random.Generator) -> list[tuple[np.ndarray, np.ndarray]]:
    """Sinh các góc chụp hợp lệ nằm gọn trong khung ảnh 1280×720."""
    views: list[tuple[np.ndarray, np.ndarray]] = []
    # Với full_coverage, rải đều mục tiêu tâm bàn cờ trên lưới ảnh (gồm 4 góc, rìa và trung tâm)
    targets = [
        (-0.48, -0.25), (0.0, -0.25), (0.48, -0.25),
        (-0.50,  0.00), (0.0,  0.00), (0.50,  0.00),
        (-0.48,  0.25), (0.0,  0.25), (0.48,  0.25),
        (-0.35, -0.18), (0.35, -0.18), (-0.35, 0.18), (0.35, 0.18),
        (0.0, 0.0), (0.15, -0.10),
    ]
    attempts = 0
    while len(views) < n_views and attempts < 5000:
        attempts += 1
        if mode == "center_only":
            z = float(rng.uniform(1.65, 2.15))
            tx = float(rng.uniform(-0.14, 0.14))
            ty = float(rng.uniform(-0.08, 0.08))
            rx = float(np.radians(rng.uniform(-8.0, 8.0)))
            ry = float(np.radians(rng.uniform(-8.0, 8.0)))
            rz = float(np.radians(rng.uniform(-12.0, 12.0)))
            margin_x = (400.0, 880.0)
            margin_y = (220.0, 500.0)
        else:
            z = float(rng.uniform(1.15, 2.35))
            gx, gy = targets[len(views) % len(targets)]
            tx = float((gx + rng.uniform(-0.06, 0.06)) * z)
            ty = float((gy + rng.uniform(-0.05, 0.05)) * z)
            rx = float(np.radians(rng.uniform(-32.0, 32.0)))
            ry = float(np.radians(rng.uniform(-32.0, 32.0)))
            rz = float(np.radians(rng.uniform(-35.0, 35.0)))
            margin_x = (25.0, W - 25.0)
            margin_y = (25.0, H - 25.0)

        rvec = np.array([rx, ry, rz], dtype=float)
        tvec = np.array([tx, ty, z], dtype=float)
        uv = project_distorted(board, rvec, tvec, F_TRUE, CX_TRUE, CY_TRUE, K1_TRUE)
        if (np.all(uv[:, 0] >= margin_x[0]) and np.all(uv[:, 0] <= margin_x[1])
                and np.all(uv[:, 1] >= margin_y[0]) and np.all(uv[:, 1] <= margin_y[1])):
            views.append((rvec, tvec))
    assert len(views) == n_views, f"Không sinh đủ {n_views} góc chụp cho {mode}"
    return views


def calibrate_lm(board: np.ndarray, obs_uvs: list[np.ndarray], init_views: list[tuple[np.ndarray, np.ndarray]],
                 init_intrinsics: tuple[float, float, float, float], max_iters: int = 35) -> tuple[np.ndarray, float]:
    """Hiệu chuẩn đồng thời (f, cx, cy, k1) và các pose bàn cờ bằng Levenberg–Marquardt (Jacobian sai phân trung tâm)."""
    n_views = len(obs_uvs)
    obs = np.vstack(obs_uvs).ravel()

    # Vector tham số: [f, cx, cy, k1, rvec_0(3), tvec_0(3), ..., rvec_{M-1}(3), tvec_{M-1}(3)]
    params = np.empty(4 + 6 * n_views, dtype=float)
    params[:4] = init_intrinsics
    for i, (rv, tv) in enumerate(init_views):
        params[4 + 6 * i : 4 + 6 * i + 3] = rv
        params[4 + 6 * i + 3 : 4 + 6 * i + 6] = tv

    def residuals(p: np.ndarray) -> np.ndarray:
        f, cx, cy, k1 = p[0], p[1], p[2], p[3]
        preds = []
        for i in range(n_views):
            rv = p[4 + 6 * i : 4 + 6 * i + 3]
            tv = p[4 + 6 * i + 3 : 4 + 6 * i + 6]
            preds.append(project_distorted(board, rv, tv, f, cx, cy, k1))
        return np.vstack(preds).ravel() - obs

    def jacobian(p: np.ndarray, r0: np.ndarray) -> np.ndarray:
        n_res = r0.size
        n_par = p.size
        J = np.zeros((n_res, n_par), dtype=float)
        # Cột intrinsics ảnh hưởng tới tất cả các view
        for j, eps in enumerate((1e-3, 1e-3, 1e-3, 1e-6)):
            p_hi = p.copy(); p_hi[j] += eps
            p_lo = p.copy(); p_lo[j] -= eps
            J[:, j] = (residuals(p_hi) - residuals(p_lo)) / (2.0 * eps)
        # Cột pose của view i chỉ ảnh hưởng tới block của view i (tăng tốc gấp M lần)
        block = 2 * board.shape[0]
        f, cx, cy, k1 = p[0], p[1], p[2], p[3]
        for i in range(n_views):
            row0, row1 = i * block, (i + 1) * block
            base = 4 + 6 * i
            rv = p[base : base + 3]
            tv = p[base + 3 : base + 6]
            for k in range(6):
                eps = 1e-5
                if k < 3:
                    rv_hi = rv.copy(); rv_hi[k] += eps
                    rv_lo = rv.copy(); rv_lo[k] -= eps
                    uv_hi = project_distorted(board, rv_hi, tv, f, cx, cy, k1).ravel()
                    uv_lo = project_distorted(board, rv_lo, tv, f, cx, cy, k1).ravel()
                else:
                    tv_hi = tv.copy(); tv_hi[k - 3] += eps
                    tv_lo = tv.copy(); tv_lo[k - 3] -= eps
                    uv_hi = project_distorted(board, rv, tv_hi, f, cx, cy, k1).ravel()
                    uv_lo = project_distorted(board, rv, tv_lo, f, cx, cy, k1).ravel()
                J[row0:row1, base + k] = (uv_hi - uv_lo) / (2.0 * eps)
        return J

    lam = 1e-3
    r = residuals(params)
    cost = float(0.5 * np.dot(r, r))
    for _ in range(max_iters):
        J = jacobian(params, r)
        JTJ = J.T @ J
        g = J.T @ r
        diag = np.maximum(np.diag(JTJ), 1e-8)
        accepted = False
        for _ in range(8):
            A = JTJ + lam * np.diag(diag)
            try:
                step = np.linalg.solve(A, -g)
            except np.linalg.LinAlgError:
                lam *= 10.0
                continue
            cand = params + step
            r_cand = residuals(cand)
            cost_cand = float(0.5 * np.dot(r_cand, r_cand))
            if cost_cand < cost:
                params = cand
                r = r_cand
                rel = abs(cost - cost_cand) / max(cost, 1e-12)
                cost = cost_cand
                lam = max(lam * 0.3, 1e-9)
                accepted = True
                if rel < 1e-9 or np.linalg.norm(step[:4]) < 1e-6:
                    rms = float(np.sqrt(np.mean(np.sum(r.reshape(-1, 2) ** 2, axis=1))))
                    return params[:4], rms
                break
            lam *= 5.0
        if not accepted:
            break

    rms = float(np.sqrt(np.mean(np.sum(r.reshape(-1, 2) ** 2, axis=1))))
    return params[:4], rms


def eval_full_frame_rms(intr_est: np.ndarray, test_points_C: np.ndarray) -> float:
    """Đánh giá sai số chiếu trên lưới điểm 3D phủ đều toàn ảnh (kể cả rìa/góc) khi dùng intrinsics ước lượng."""
    x = test_points_C[:, 0] / test_points_C[:, 2]
    y = test_points_C[:, 1] / test_points_C[:, 2]
    r2 = x * x + y * y
    uv_true = np.column_stack([
        F_TRUE * x * (1.0 + K1_TRUE * r2) + CX_TRUE,
        F_TRUE * y * (1.0 + K1_TRUE * r2) + CY_TRUE,
    ])
    f, cx, cy, k1 = intr_est
    uv_est = np.column_stack([
        f * x * (1.0 + k1 * r2) + cx,
        f * y * (1.0 + k1 * r2) + cy,
    ])
    return float(np.sqrt(np.mean(np.sum((uv_est - uv_true) ** 2, axis=1))))


def main() -> None:
    board = make_board_points(nx=8, ny=6, square_m=0.06)
    n_views = 15
    n_trials = 12
    noise_px = 0.30

    # Tập điểm kiểm thử phủ đều toàn ảnh 1280×720 ở Z = 2 m
    gx, gy = np.meshgrid(np.linspace(-0.72, 0.72, 13), np.linspace(-0.40, 0.40, 9))
    test_P_C = np.column_stack([gx.ravel() * 2.0, gy.ravel() * 2.0, np.full(gx.size, 2.0)])

    summary = {
        "config": {
            "image_size": [int(W), int(H)],
            "board_corners": [8, 6],
            "square_m": 0.06,
            "n_views": n_views,
            "n_trials": n_trials,
            "pixel_noise_sigma_px": noise_px,
            "true_intrinsics": {"f": F_TRUE, "cx": CX_TRUE, "cy": CY_TRUE, "k1": K1_TRUE},
        },
        "modes": {},
    }

    sample_uvs_for_plot: dict[str, np.ndarray] = {}
    trial_data: dict[str, dict[str, list[float]]] = {}

    for mode in ("center_only", "full_coverage"):
        train_rms_list, f_err_list, k1_err_list, test_rms_list, f_est_list = [], [], [], [], []
        for trial in range(n_trials):
            rng = np.random.default_rng(2026 + trial * 37 + (0 if mode == "center_only" else 1000))
            views = sample_views(mode, n_views, board, rng)
            obs_uvs = [
                project_distorted(board, rv, tv, F_TRUE, CX_TRUE, CY_TRUE, K1_TRUE)
                + rng.normal(0.0, noise_px, size=(board.shape[0], 2))
                for rv, tv in views
            ]
            if trial == 0:
                sample_uvs_for_plot[mode] = np.vstack(obs_uvs)

            # Khởi tạo có nhiễu nhẹ quanh giá trị danh định (mô phỏng khởi tạo Zhang ban đầu)
            init_intr = (
                F_TRUE + float(rng.uniform(-40.0, 40.0)),
                CX_TRUE + float(rng.uniform(-15.0, 15.0)),
                CY_TRUE + float(rng.uniform(-15.0, 15.0)),
                0.0,
            )
            init_views = [
                (rv + rng.normal(0.0, 0.015, 3), tv + rng.normal(0.0, 0.03, 3))
                for rv, tv in views
            ]
            intr_est, train_rms = calibrate_lm(board, obs_uvs, init_views, init_intr)
            test_rms = eval_full_frame_rms(intr_est, test_P_C)

            train_rms_list.append(train_rms)
            f_est_list.append(float(intr_est[0]))
            f_err_list.append(abs(float(intr_est[0]) - F_TRUE))
            k1_err_list.append(abs(float(intr_est[3]) - K1_TRUE))
            test_rms_list.append(test_rms)

        trial_data[mode] = {
            "train_rms_px": train_rms_list,
            "f_abs_err_px": f_err_list,
            "k1_abs_err": k1_err_list,
            "test_rms_full_px": test_rms_list,
        }
        summary["modes"][mode] = {
            "train_rms_px_mean": float(np.mean(train_rms_list)),
            "train_rms_px_std": float(np.std(train_rms_list)),
            "f_est_mean": float(np.mean(f_est_list)),
            "f_abs_err_px_mean": float(np.mean(f_err_list)),
            "f_abs_err_px_std": float(np.std(f_err_list)),
            "f_abs_err_px_max": float(np.max(f_err_list)),
            "f_rel_err_pct_mean": float(100.0 * np.mean(f_err_list) / F_TRUE),
            "k1_abs_err_mean": float(np.mean(k1_err_list)),
            "test_rms_full_px_mean": float(np.mean(test_rms_list)),
            "test_rms_full_px_std": float(np.std(test_rms_list)),
        }

    summary["ratios_center_over_full"] = {
        "f_abs_err_ratio": round(
            summary["modes"]["center_only"]["f_abs_err_px_mean"]
            / max(summary["modes"]["full_coverage"]["f_abs_err_px_mean"], 1e-9),
            2,
        ),
        "k1_abs_err_ratio": round(
            summary["modes"]["center_only"]["k1_abs_err_mean"]
            / max(summary["modes"]["full_coverage"]["k1_abs_err_mean"], 1e-9),
            2,
        ),
        "test_rms_full_ratio": round(
            summary["modes"]["center_only"]["test_rms_full_px_mean"]
            / max(summary["modes"]["full_coverage"]["test_rms_full_px_mean"], 1e-9),
            2,
        ),
    }
    write_json(LAB / "results" / "stretch_ST3.json", summary)

    # Vẽ hình minh hoạ 3 ô: độ phủ ảnh (center vs full) và so sánh RMS huấn luyện vs sai số f / RMS toàn ảnh
    fig, axes = plt.subplots(1, 3, figsize=(13.5, 4.2))

    for ax, mode, title, col in (
        (axes[0], "center_only", "Cách 1: Chỉ giữa ảnh", "#d62728"),
        (axes[1], "full_coverage", "Cách 2: Phủ đều toàn ảnh", "#1f77b4"),
    ):
        pts = sample_uvs_for_plot[mode]
        ax.scatter(pts[:, 0], pts[:, 1], s=5, alpha=0.55, color=col)
        ax.set_xlim(0, W)
        ax.set_ylim(H, 0)
        ax.set_aspect("equal", adjustable="box")
        ax.set_title(title)
        ax.set_xlabel("u (px)")
        ax.set_ylabel("v (px)")
        ax.grid(True, alpha=0.3)

    ax3 = axes[2]
    metrics = ["RMS tập calib\n(px)", "Sai số |Δf|\n(px)", "RMS toàn ảnh\n(px)"]
    c_vals = [
        summary["modes"]["center_only"]["train_rms_px_mean"],
        summary["modes"]["center_only"]["f_abs_err_px_mean"],
        summary["modes"]["center_only"]["test_rms_full_px_mean"],
    ]
    f_vals = [
        summary["modes"]["full_coverage"]["train_rms_px_mean"],
        summary["modes"]["full_coverage"]["f_abs_err_px_mean"],
        summary["modes"]["full_coverage"]["test_rms_full_px_mean"],
    ]
    x = np.arange(len(metrics))
    w_bar = 0.36
    b1 = ax3.bar(x - w_bar / 2, c_vals, w_bar, color="#d62728", alpha=0.85, label="Chỉ giữa ảnh")
    b2 = ax3.bar(x + w_bar / 2, f_vals, w_bar, color="#1f77b4", alpha=0.85, label="Phủ đều ảnh")
    for bars in (b1, b2):
        for bar in bars:
            h_val = bar.get_height()
            ax3.text(bar.get_x() + bar.get_width() / 2, h_val + 0.4, f"{h_val:.2f}",
                     ha="center", va="bottom", fontsize=8)
    ax3.set_xticks(x)
    ax3.set_xticklabels(metrics, fontsize=8.5)
    ax3.set_ylabel("Giá trị trung bình qua 12 lượt (px)")
    ax3.set_title("RMS thấp chưa chắc f đúng")
    ax3.grid(True, axis="y", alpha=0.3)
    ax3.legend(fontsize=8)

    fig.tight_layout()
    fig.savefig(LAB / "results" / "fig_stretch_ST3.png", dpi=150)
    plt.close(fig)

    print(json.dumps(summary, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
