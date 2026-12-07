"""CP4 · Chẩn đoán lệch khi đứng yên (slide 37–39, 52).

Khi robot đứng yên, độ trễ thời gian không gây lệch, nên mọi lệch giữa LiDAR và camera ở đoạn S0 đều do
sai số lắp đặt. Từ dữ liệu chỉ đo được ᶜT_L, nên lab quy ước coi ᴮT_C là đúng và sửa ᴮT_L (docs/FRAMES.md):
    ᴮT_L_mới = make_T(rot_z(theta) @ R_cũ, t_cũ + (0, d, 0))
"""
from __future__ import annotations

import numpy as np

from lib.poles import scan_centers

from . import camera, frames


def pole_residuals(log, calib: dict, segment: str = "S0") -> dict:
    """Độ lệch pixel giữa tâm cọc từ LiDAR (đã chiếu lên ảnh) và vị trí cọc camera phát hiện, trung bình theo từng cọc.

    Các bước:
      1. Lấy tâm cọc trong {L} (lib.poles.scan_centers) ở các vòng quét có scan_stamp thuộc đoạn;
         lấy trung bình theo từng cọc.
      2. Lấy (u, v) của camera có t_meas thuộc đoạn; lấy trung bình theo từng cọc.
      3. Đưa tâm LiDAR sang {C} bằng frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"]).
      4. Chiếu lên ảnh bằng camera.project.
    Chỉ giữ các cọc có ở cả hai nguồn.

    Trả dict các mảng (theo pole_id tăng dần): pole_id, Z (độ sâu trong {C}, m), du, dv (px, LiDAR − camera),
    c_L (n, 3) tâm trung bình trong {L}, uv_cam (n, 2).
    """
    t0, t1 = log.segment(segment)
    cen = scan_centers(log.lidar, calib["pole_radius"])
    stamps = log.lidar["scan_stamp"][cen["scan_id"]]
    m_l = (stamps >= t0) & (stamps <= t1)

    lidar_by_pole = {}
    for pid in np.unique(cen["pole_id"][m_l]):
        sel = m_l & (cen["pole_id"] == pid)
        lidar_by_pole[int(pid)] = np.mean(cen["c_L"][sel], axis=0)

    cam = log.camera
    m_c = (cam["t_meas"] >= t0) & (cam["t_meas"] <= t1)
    cam_by_pole = {}
    for pid in np.unique(cam["pole_id"][m_c]):
        sel = m_c & (cam["pole_id"] == pid)
        cam_by_pole[int(pid)] = np.array([np.mean(cam["u"][sel]), np.mean(cam["v"][sel])], dtype=float)

    common_ids = sorted(set(lidar_by_pole) & set(cam_by_pole))
    if not common_ids:
        return {
            "pole_id": np.array([], dtype=int),
            "Z": np.array([], dtype=float),
            "du": np.array([], dtype=float),
            "dv": np.array([], dtype=float),
            "c_L": np.empty((0, 3), dtype=float),
            "uv_cam": np.empty((0, 2), dtype=float),
        }

    pole_id = np.asarray(common_ids, dtype=int)
    c_L = np.asarray([lidar_by_pole[pid] for pid in common_ids], dtype=float)
    uv_cam = np.asarray([cam_by_pole[pid] for pid in common_ids], dtype=float)

    T_C_L = frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"])
    P_C = frames.transform(T_C_L, c_L)
    uv_lidar, _ = camera.project(calib["K"], P_C)

    return {
        "pole_id": pole_id,
        "Z": P_C[:, 2],
        "du": uv_lidar[:, 0] - uv_cam[:, 0],
        "dv": uv_lidar[:, 1] - uv_cam[:, 1],
        "c_L": c_L,
        "uv_cam": uv_cam,
    }


def classify_offset(Z, du, f: float) -> dict:
    """Phép thử slide 38: fit du = a + b/Z (bình phương tối thiểu).

    Lệch xoay θ cho Δu ≈ f·tanθ không đổi theo khoảng cách (số hạng a); lệch tịnh tiến d cho Δu ≈ f·d/Z (số hạng b).
    Trả {"a_px", "b_px_m", "theta_deg" = degrees(atan(a/f)), "d_m" = b/f,
         "kind": "rotation" nếu |d| < 0,01 m, "translation" nếu |a| < 1 px, ngược lại "both"}.
    Cần ít nhất 2 khoảng cách khác nhau; ít hơn thì ném ValueError.
    """
    Z = np.asarray(Z, dtype=float).ravel()
    du = np.asarray(du, dtype=float).ravel()
    if Z.size < 2 or np.ptp(Z) < 1e-9:
        raise ValueError("classify_offset yêu cầu ít nhất 2 khoảng cách Z khác nhau")
    A = np.column_stack([np.ones_like(Z), 1.0 / Z])
    sol, *_ = np.linalg.lstsq(A, du, rcond=None)
    a_px = float(sol[0])
    b_px_m = float(sol[1])
    f = float(f)
    theta_deg = float(np.degrees(np.arctan(a_px / f)))
    d_m = float(b_px_m / f)
    if abs(d_m) < 0.01:
        kind = "rotation"
    elif abs(a_px) < 1.0:
        kind = "translation"
    else:
        kind = "both"
    return {
        "a_px": a_px,
        "b_px_m": b_px_m,
        "theta_deg": theta_deg,
        "d_m": d_m,
        "kind": kind,
    }


def refine_extrinsics(log, calib: dict, init: dict | None = None,
                      span_deg: float = 0.3, span_m: float = 0.03) -> tuple[dict, dict]:
    """Ước lượng (theta, d) bằng quét lưới, cực tiểu RMS pixel trên đoạn S0.

    init: kết quả classify_offset (dùng theta_deg, d_m làm tâm lưới); None thì tự gọi pole_residuals + classify_offset.
    Lưới thô: theta trong [theta_init − span_deg, theta_init + span_deg], d trong [d_init − span_m, d_init + span_m],
    mỗi chiều 31 điểm. Sau đó quét lưới mịn 31×31 quanh điểm tốt nhất, với bước bằng 1/10 bước của lưới thô.
    Trả (calib_mới, info) với calib_mới là bản sao calib có T_B_L đã sửa theo quy ước đầu tệp,
    info = {"theta_deg", "d_m", "rms_before_px", "rms_after_px"}.
    """
    res = pole_residuals(log, calib, "S0")
    K = np.asarray(calib["K"], dtype=float)
    if init is None:
        init = classify_offset(res["Z"], res["du"], float(K[0, 0]))

    c_L = res["c_L"]
    uv_cam = res["uv_cam"]
    T_B_L_old = np.asarray(calib["T_B_L"], dtype=float)
    T_B_C = np.asarray(calib["T_B_C"], dtype=float)
    R_old = T_B_L_old[:3, :3]
    t_old = T_B_L_old[:3, 3]

    def build_T_B_L(theta_deg: float, d_m: float) -> np.ndarray:
        R_new = frames.rot_z(np.radians(theta_deg)) @ R_old
        t_new = t_old + np.array([0.0, d_m, 0.0], dtype=float)
        return frames.make_T(R_new, t_new)

    def cost(theta_deg: float, d_m: float) -> float:
        T_C_L = frames.lidar_to_camera_T(build_T_B_L(theta_deg, d_m), T_B_C)
        P_C = frames.transform(T_C_L, c_L)
        uv_hat, _ = camera.project(K, P_C)
        return camera.reprojection_rmse(uv_cam, uv_hat)

    rms_before = cost(0.0, 0.0)

    def search_grid(thetas: np.ndarray, ds: np.ndarray) -> tuple[float, float, float]:
        best_rms = float("inf")
        best_th = float(thetas[0])
        best_d = float(ds[0])
        for th in thetas:
            for d in ds:
                c = cost(float(th), float(d))
                if c < best_rms:
                    best_rms = c
                    best_th = float(th)
                    best_d = float(d)
        return best_th, best_d, best_rms

    th0 = float(init["theta_deg"])
    d0 = float(init["d_m"])
    best_th, best_d, _ = search_grid(
        np.linspace(th0 - span_deg, th0 + span_deg, 31),
        np.linspace(d0 - span_m, d0 + span_m, 31),
    )
    best_th, best_d, rms_after = search_grid(
        np.linspace(best_th - span_deg / 10.0, best_th + span_deg / 10.0, 31),
        np.linspace(best_d - span_m / 10.0, best_d + span_m / 10.0, 31),
    )

    calib_new = dict(calib)
    calib_new["T_B_L"] = build_T_B_L(best_th, best_d)
    info = {
        "theta_deg": float(best_th),
        "d_m": float(best_d),
        "rms_before_px": float(rms_before),
        "rms_after_px": float(rms_after),
    }
    return calib_new, info
