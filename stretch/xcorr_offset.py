"""Stretch ST2: ước lượng τ bằng cross-correlation yaw-rate odom ↔ LiDAR (không dùng camera).

Ý tưởng:
- Với mỗi cọc xuất hiện ở hai vòng quét LiDAR liên tiếp (s, s+1) quanh đoạn quay S3 (gồm cả chuyển tiếp
  tăng/giảm tốc góc), góc phương vị α(s) = atan2(y_L, x_L) quay ngược chiều với góc yaw của robot:
      ω_lidar = −wrap(α(s+1) − α(s)) / (t_raw(s+1) − t_raw(s)),  với t_raw = scan_stamp + t_rel.
- Vì mỗi cọc có đường kính nhỏ nên t_rel gần như tức thời (tránh méo vòng quét như tường dài).
- So sánh ω_lidar với tốc độ quay trung bình của odometry trên đúng cùng khoảng [t1 − τ, t2 − τ]:
      ω_odom(τ) = (yaw_odom(t2 − τ) − yaw_odom(t1 − τ)) / (t2 − t1).
- Tìm τ cực đại hoá tương quan Pearson r(τ) (và cực tiểu hoá RMSE tốc độ góc).
- Đồng thời so sánh thêm với: (1) phương pháp góc tường chưa deskew, (2) đoạn không quay S0–S2, và
  (3) lõi quay đều S3 (không gồm chuyển tiếp), rồi đối chiếu với estimate_tau (dùng camera) ở CP5.

Chạy từ thư mục gốc repo:
    python stretch/xcorr_offset.py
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

from lib.io import load_log, write_json
from lib.poles import scan_centers


def _wrap_pi(angle: np.ndarray | float) -> np.ndarray | float:
    return np.arctan2(np.sin(angle), np.cos(angle))


def _pole_yaw_rate_samples(log, t_min: float, t_max: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Trả (t1_raw, t2_raw, omega_lidar_rad_s) từ các cặp cọc ở hai vòng quét liên tiếp."""
    cen = scan_centers(log.lidar, log.calib["pole_radius"])
    t_raw = log.lidar["scan_stamp"][cen["scan_id"]] + cen["t_rel"]
    t1s, t2s, ws = [], [], []
    for pid in np.unique(cen["pole_id"]):
        m = cen["pole_id"] == pid
        sids = cen["scan_id"][m]
        ang = np.arctan2(cen["c_L"][m, 1], cen["c_L"][m, 0])
        tr = t_raw[m]
        order = np.argsort(sids)
        sids, ang, tr = sids[order], ang[order], tr[order]
        for i in range(len(sids) - 1):
            if sids[i + 1] != sids[i] + 1:
                continue
            if tr[i] < t_min or tr[i + 1] > t_max:
                continue
            dt = tr[i + 1] - tr[i]
            if not (0.04 < dt < 0.20):
                continue
            da = float(_wrap_pi(ang[i + 1] - ang[i]))
            t1s.append(float(tr[i]))
            t2s.append(float(tr[i + 1]))
            ws.append(-da / dt)
    return np.asarray(t1s, float), np.asarray(t2s, float), np.asarray(ws, float)


def _wall_yaw_rate_samples(log, t_min: float, t_max: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Trả (t1_raw, t2_raw, omega_lidar_rad_s) từ hướng đường thẳng tường (label == 0) qua PCA."""
    L = log.lidar
    n_scans = len(L["scan_stamp"])
    t_wall, phi_wall, sids = [], [], []
    for s in range(n_scans):
        m = (L["scan_id"] == s) & (L["label"] == 0)
        if m.sum() < 20:
            continue
        P = L["points"][m]
        xy = P[:, :2]
        xy_c = xy - xy.mean(axis=0)
        _, _, vh = np.linalg.svd(xy_c, full_matrices=False)
        v = vh[0]
        t_wall.append(float(L["scan_stamp"][s] + P[:, 3].mean()))
        phi_wall.append(float(np.arctan2(v[1], v[0])))
        sids.append(s)

    t1s, t2s, ws = [], [], []
    for i in range(len(sids) - 1):
        if sids[i + 1] != sids[i] + 1:
            continue
        if t_wall[i] < t_min or t_wall[i + 1] > t_max:
            continue
        dt = t_wall[i + 1] - t_wall[i]
        if not (0.04 < dt < 0.20):
            continue
        # Hướng đường thẳng tuần hoàn theo chu kỳ π
        dphi = 0.5 * float(_wrap_pi(2.0 * (phi_wall[i + 1] - phi_wall[i])))
        t1s.append(t_wall[i])
        t2s.append(t_wall[i + 1])
        ws.append(-dphi / dt)
    return np.asarray(t1s, float), np.asarray(t2s, float), np.asarray(ws, float)


def _sweep_tau(t1: np.ndarray, t2: np.ndarray, w_l: np.ndarray, odom: dict, grid_ms: np.ndarray) -> dict:
    t_o = np.asarray(odom["t"], float)
    yaw_o = np.unwrap(np.asarray(odom["yaw"], float))
    corrs, rmses_deg_s = [], []
    for g in grid_ms:
        tau = float(g) / 1000.0
        valid = (t1 - tau >= t_o[0]) & (t2 - tau <= t_o[-1])
        if valid.sum() < 5:
            corrs.append(float("nan"))
            rmses_deg_s.append(float("nan"))
            continue
        y1 = np.interp(t1[valid] - tau, t_o, yaw_o)
        y2 = np.interp(t2[valid] - tau, t_o, yaw_o)
        wo = (y2 - y1) / (t2[valid] - t1[valid])
        wl = w_l[valid]
        if np.std(wo) < 1e-6 or np.std(wl) < 1e-6:
            c = float("nan")
        else:
            c = float(np.corrcoef(wo, wl)[0, 1])
        r = float(np.degrees(np.sqrt(np.mean((wo - wl) ** 2))))
        corrs.append(c)
        rmses_deg_s.append(r)

    corrs_arr = np.asarray(corrs, float)
    rmses_arr = np.asarray(rmses_deg_s, float)
    best_c_idx = int(np.nanargmax(corrs_arr)) if np.any(np.isfinite(corrs_arr)) else 0
    best_r_idx = int(np.nanargmin(rmses_arr)) if np.any(np.isfinite(rmses_arr)) else 0
    return {
        "n_samples": int(len(w_l)),
        "tau_xcorr_ms": float(grid_ms[best_c_idx]),
        "peak_corr": float(corrs_arr[best_c_idx]),
        "tau_rmse_ms": float(grid_ms[best_r_idx]),
        "min_rmse_deg_s": float(rmses_arr[best_r_idx]),
        "corr_at_0ms": float(corrs_arr[int(np.argmin(np.abs(grid_ms - 0.0)))]),
        "rmse_at_0ms_deg_s": float(rmses_arr[int(np.argmin(np.abs(grid_ms - 0.0)))]),
        "corrs": corrs,
        "rmses_deg_s": rmses_deg_s,
    }


def _scan_averaged_omega(t1: np.ndarray, t2: np.ndarray, w_l: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Gộp các mẫu cọc trong cùng khoảng quét để vẽ đường ω_lidar(t) rõ ràng."""
    t_mid = 0.5 * (t1 + t2)
    bins = np.round(t_mid * 10.0) / 10.0
    ts, ws = [], []
    for b in np.unique(bins):
        m = bins == b
        ts.append(float(np.mean(t_mid[m])))
        ws.append(float(np.mean(w_l[m])))
    return np.asarray(ts, float), np.asarray(ws, float)


def main() -> None:
    log = load_log(LAB / "data" / "my_log")
    t_s3_0, t_s3_1 = log.segment("S3")
    t_end = float(log.odom["t"][-1])

    # Cửa sổ quanh S3 (gồm đoạn đứng/chạy trước S3 + tăng tốc quay + quay đều + giảm tốc quay)
    turn_win = (max(0.0, t_s3_0 - 1.85), t_end + 0.5)
    grid_ms = np.arange(-50.0, 250.0 + 1e-9, 0.25)

    # 1. Chính: cọc trên cửa sổ quanh S3
    t1_p, t2_p, w_p = _pole_yaw_rate_samples(log, *turn_win)
    res_poles = _sweep_tau(t1_p, t2_p, w_p, log.odom, grid_ms)

    # 2. So sánh: hướng tường (chưa deskew) trên cùng cửa sổ
    t1_w, t2_w, w_w = _wall_yaw_rate_samples(log, *turn_win)
    res_wall = _sweep_tau(t1_w, t2_w, w_w, log.odom, grid_ms)

    # 3. Đối chứng: đoạn không quay (S0–S2) bằng tường (tường không bị parallax khi chạy thẳng)
    t_s2_1 = log.segment("S2")[1]
    t1_nt, t2_nt, w_nt = _wall_yaw_rate_samples(log, 0.0, t_s2_1)
    res_noturn = _sweep_tau(t1_nt, t2_nt, w_nt, log.odom, grid_ms)

    # 4. Đối chứng: lõi quay đều S3 (loại trừ 2 biên tăng/giảm tốc góc)
    t1_core, t2_core, w_core = _pole_yaw_rate_samples(log, t_s3_0 + 0.2, t_s3_1 - 0.1)
    res_s3_core = _sweep_tau(t1_core, t2_core, w_core, log.odom, grid_ms)

    # Đọc estimate_tau từ CP5 để đối chiếu
    cp5_path = LAB / "results" / "cp5_time.json"
    tau_cp5_ms = float(json.loads(cp5_path.read_text(encoding="utf-8"))["tau_ms"]) if cp5_path.exists() else None

    out = {
        "mshv": log.meta.get("mshv"),
        "turn_window_s": [round(turn_win[0], 3), round(t_end, 3)],
        "tau_cp5_camera_ms": tau_cp5_ms,
        "poles_turn_window": {
            k: v for k, v in res_poles.items() if k not in ("corrs", "rmses_deg_s")
        },
        "diff_poles_xcorr_minus_cp5_ms": (
            round(res_poles["tau_xcorr_ms"] - tau_cp5_ms, 3) if tau_cp5_ms is not None else None
        ),
        "diff_poles_rmse_minus_cp5_ms": (
            round(res_poles["tau_rmse_ms"] - tau_cp5_ms, 3) if tau_cp5_ms is not None else None
        ),
        "wall_turn_window_undeskewed": {
            k: v for k, v in res_wall.items() if k not in ("corrs", "rmses_deg_s")
        },
        "non_turning_S0_S2_wall": {
            k: v for k, v in res_noturn.items() if k not in ("corrs", "rmses_deg_s")
        },
        "steady_turn_S3_core_poles": {
            k: v for k, v in res_s3_core.items() if k not in ("corrs", "rmses_deg_s")
        },
    }
    write_json(LAB / "results" / "stretch_ST2.json", out)

    # Vẽ hình minh hoạ
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.5, 4.4))

    ax1.plot(grid_ms, res_poles["corrs"], color="#1f77b4", lw=2, label="Cọc (quanh S3) — Pearson r")
    ax1.plot(grid_ms, res_wall["corrs"], color="#ff7f0e", lw=1.5, ls="--", label="Tường chưa deskew — Pearson r")
    ax1.axvline(res_poles["tau_xcorr_ms"], color="#1f77b4", ls=":", lw=1.6,
                label=f"τ_xcorr (cọc) = {res_poles['tau_xcorr_ms']:.2f} ms")
    if tau_cp5_ms is not None:
        ax1.axvline(tau_cp5_ms, color="#2ca02c", ls="-.", lw=1.5,
                    label=f"τ_CP5 (camera) = {tau_cp5_ms:.2f} ms")
    ax1.set_xlabel("Độ lệch thời gian thử τ (ms)")
    ax1.set_ylabel("Hệ số tương quan Pearson r(τ)")
    ax1.set_title("ST2: Cross-correlation yaw-rate odom ↔ LiDAR")
    ax1.grid(True, alpha=0.3)
    ax1.legend(fontsize=8, loc="lower center")

    t_o = np.asarray(log.odom["t"], float)
    w_o_deg = np.degrees(np.gradient(np.unwrap(np.asarray(log.odom["yaw"], float)), t_o))
    m_plot = t_o >= 16.4
    t_l_avg, w_l_avg = _scan_averaged_omega(t1_p, t2_p, w_p)
    w_l_deg = np.degrees(w_l_avg)
    tau_est_s = res_poles["tau_xcorr_ms"] / 1000.0

    ax2.plot(t_o[m_plot], w_o_deg[m_plot], color="black", lw=2, label="Odometry ω(t)")
    ax2.plot(t_l_avg, w_l_deg, "o--", color="#d62728", ms=3.5, lw=1.2, alpha=0.8, label="LiDAR chưa bù (τ = 0)")
    ax2.plot(t_l_avg - tau_est_s, w_l_deg, "s-", color="#1f77b4", ms=3.5, lw=1.4,
             label=f"LiDAR đã bù (τ = {res_poles['tau_xcorr_ms']:.2f} ms)")
    ax2.set_xlim(16.6, 21.1)
    ax2.set_xlabel("Thời gian (s)")
    ax2.set_ylabel("Tốc độ quay ω (°/s)")
    ax2.set_title("Khớp chuỗi tốc độ quay quanh đoạn S3")
    ax2.grid(True, alpha=0.3)
    ax2.legend(fontsize=8, loc="lower center")

    fig.tight_layout()
    fig.savefig(LAB / "results" / "fig_stretch_ST2.png", dpi=150)
    plt.close(fig)

    print(json.dumps(out, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
