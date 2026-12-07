"""Stretch ST2: ước lượng τ bằng cross-correlation yaw-rate odom ↔ LiDAR, không dùng camera. Xem docs/STRETCH.md.

Ý tưởng:
  * LiDAR: mỗi vòng quét fit một đường thẳng qua các điểm tường (label 0) trong {L}. Tường đứng yên trong {W}, nên khi
    robot quay một góc Δψ thì góc của tường trong {L} quay ngược lại −Δψ. Tốc độ quay theo LiDAR ở giữa hai vòng quét
    liên tiếp là −Δφ/Δt. Timestamp thô của mỗi vòng quét là scan_stamp + trung bình t_rel của các điểm tường.
  * Odom: với một τ thử, lấy độ đổi yaw giữa đúng hai thời điểm (t_raw − τ) đó, chia cho Δt.
  * Chọn τ làm hai chuỗi tốc độ quay tương quan nhất (normalized cross-correlation, NCC). Thông tin nằm ở lúc robot
    bắt đầu và dừng quay; khi chạy thẳng tốc độ quay ≈ 0, hai chuỗi chỉ còn nhiễu nên không xác định được τ.

Chạy: python stretch/xcorr_offset.py   (ghi results/stretch_ST2.json và results/stretch_ST2.png)
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

LAB = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(LAB))

from lib.io import load_log  # noqa: E402

RES = LAB / "results"


def wall_angles(log) -> tuple[np.ndarray, np.ndarray]:
    """Góc (rad) của đường tường trong {L} và timestamp thô (scan_stamp + t_rel trung bình) cho từng vòng quét."""
    L = log.lidar
    t_raw, phi = [], []
    for s in range(len(L["scan_stamp"])):
        m = (L["scan_id"] == s) & (L["label"] == 0)
        if m.sum() < 20:
            continue
        P = L["points"][m]
        xy = P[:, :2] - P[:, :2].mean(axis=0)
        # Hướng chính (PCA) của các điểm tường = hướng đường thẳng
        _, _, vt = np.linalg.svd(xy, full_matrices=False)
        d = vt[0]
        phi.append(np.arctan2(d[1], d[0]))
        t_raw.append(L["scan_stamp"][s] + P[:, 3].mean())
    phi = np.unwrap(2 * np.asarray(phi)) / 2  # đường thẳng không có chiều: góc chỉ xác định theo mod π
    return np.asarray(t_raw), phi


def ncc(a: np.ndarray, b: np.ndarray) -> float:
    a, b = a - a.mean(), b - b.mean()
    den = np.sqrt(np.sum(a * a) * np.sum(b * b))
    return float(np.sum(a * b) / den) if den > 0 else float("nan")


def xcorr_curve(t_raw, rate_lidar, odom, grid_s, window):
    """NCC giữa tốc độ quay LiDAR và odom (đã dịch τ) trên các cặp vòng quét có trung điểm thuộc window."""
    t_odom = odom["t"]
    yaw = np.unwrap(odom["yaw"])
    t1, t2 = t_raw[:-1], t_raw[1:]
    mid = 0.5 * (t1 + t2)
    # Giữ cặp nằm trong cửa sổ và luôn nằm trong dải odom với mọi τ trên lưới (không ngoại suy)
    keep = ((mid >= window[0]) & (mid <= window[1])
            & (t1 - grid_s.max() >= t_odom[0]) & (t2 - grid_s.min() <= t_odom[-1]))
    t1, t2, rl = t1[keep], t2[keep], rate_lidar[keep]
    curve = []
    for tau in grid_s:
        ro = (np.interp(t2 - tau, t_odom, yaw) - np.interp(t1 - tau, t_odom, yaw)) / (t2 - t1)
        curve.append(ncc(rl, ro))
    return np.asarray(curve), int(keep.sum())


def refine_peak(grid, curve) -> float:
    """Đỉnh của parabol qua 3 điểm quanh cực đại (nội suy dưới bước lưới)."""
    i = int(np.nanargmax(curve))
    if 0 < i < len(grid) - 1:
        y0, y1, y2 = curve[i - 1], curve[i], curve[i + 1]
        den = y0 - 2 * y1 + y2
        if den != 0:
            return float(grid[i] + 0.5 * (y0 - y2) / den * (grid[1] - grid[0]))
    return float(grid[i])


def main() -> int:
    log = load_log()
    t_raw, phi = wall_angles(log)
    rate_lidar = -np.diff(phi) / np.diff(t_raw)  # tường quay ngược chiều robot

    grid_ms = np.arange(-50.0, 250.0 + 1e-9, 1.0)
    grid_s = grid_ms / 1000.0
    s2_end, s3 = log.meta["segments"]["S2"][1], log.meta["segments"]["S3"]
    windows = {
        "S3_with_start_stop": (s2_end, s3[1] + 0.5),  # gồm lúc bắt đầu và dừng quay
        "S3_steady_only": (s3[0] + 0.4, s3[1] - 0.4),  # chỉ phần quay đều 90°/s
        "S1_straight": tuple(log.meta["segments"]["S1"]),
    }
    out = {"method": "NCC giữa yaw rate từ góc tường LiDAR và yaw rate odom dịch τ", "grid_ms": [grid_ms[0], grid_ms[-1], 1.0],
           "windows": {}}
    curves = {}
    for name, win in windows.items():
        c, n = xcorr_curve(t_raw, rate_lidar, log.odom, grid_s, win)
        curves[name] = c
        tau = refine_peak(grid_ms, c)
        out["windows"][name] = {"window_s": list(win), "n_pairs": n, "tau_ms": tau,
                                "ncc_max": float(np.nanmax(c)), "ncc_min": float(np.nanmin(c))}

    cp5 = json.loads((RES / "cp5_time.json").read_text(encoding="utf-8"))
    tau_x = out["windows"]["S3_with_start_stop"]["tau_ms"]
    out["tau_xcorr_ms"] = tau_x
    out["tau_estimate_tau_ms"] = cp5["tau_ms"]
    out["diff_ms"] = tau_x - cp5["tau_ms"]
    (RES / "stretch_ST2.json").write_text(json.dumps(out, indent=2, ensure_ascii=False), encoding="utf-8")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, (a1, a2) = plt.subplots(1, 2, figsize=(11, 3.6))
    mid = 0.5 * (t_raw[:-1] + t_raw[1:])
    yaw = np.unwrap(log.odom["yaw"])
    m = (mid >= s2_end - 0.5) & (mid <= log.odom["t"][-1])
    a1.plot(mid[m], np.degrees(rate_lidar[m]), ".", label="LiDAR (góc tường), thời gian thô")
    a1.plot(mid[m] - tau_x / 1000, np.degrees(rate_lidar[m]), ".", ms=3, label=f"LiDAR dịch τ = {tau_x:.1f} ms")
    a1.plot(log.odom["t"], np.degrees(np.gradient(yaw, log.odom["t"])), lw=0.8, color="gray", label="odom")
    a1.set_xlim(s2_end - 0.5, log.odom["t"][-1])
    a1.set_xlabel("t (s)")
    a1.set_ylabel("yaw rate (°/s)")
    a1.legend(frameon=False, fontsize=8)
    a1.set_title("ST2 · Yaw rate LiDAR và odom")
    for name, c in curves.items():
        a2.plot(grid_ms, c, label=f"{name}: τ = {out['windows'][name]['tau_ms']:.1f} ms")
    a2.axvline(cp5["tau_ms"], color="black", ls=":", lw=0.8, label=f"estimate_tau = {cp5['tau_ms']:.2f} ms")
    a2.set_xlabel("τ thử (ms)")
    a2.set_ylabel("NCC")
    a2.legend(frameon=False, fontsize=8)
    a2.set_title("ST2 · Cross-correlation theo τ")
    fig.tight_layout()
    fig.savefig(RES / "stretch_ST2.png", dpi=120)
    print(json.dumps(out, indent=2, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
