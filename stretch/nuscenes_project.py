"""Stretch ST1: chiếu LiDAR nuScenes-mini lên CAM_FRONT, có và không có bù ego-motion. Xem docs/STRETCH.md.

Với mỗi sample (10 sample, lấy sample ở giữa của 10 scene trong v1.0-mini):
  (a) {LIDAR_TOP} → ego lúc LiDAR đo → coi như ego lúc camera chụp → {CAM_FRONT} → pixel   (bỏ qua chuyển động)
  (b) {LIDAR_TOP} → ego lúc LiDAR đo → global → ego lúc camera chụp → {CAM_FRONT} → pixel  (slide 49)
Đo trung vị ‖uv_a − uv_b‖ trên các điểm nằm trong ảnh ở cả hai cách, rồi vẽ theo tốc độ xe lúc LiDAR đo.

Cài đặt (venv riêng, KHÔNG cài vào .venv của lab để giữ numpy đã ghim):
    py -3.11 -m venv .venv-st1
    .venv-st1\\Scripts\\python.exe -m pip install nuscenes-devkit matplotlib
Dữ liệu: tải v1.0-mini từ https://www.nuscenes.org/nuscenes#download (cần tài khoản, giấy phép CC BY-NC-SA 4.0),
giải nén ra NGOÀI repo, ví dụ D:/data/nuscenes (có các thư mục maps/, samples/, sweeps/, v1.0-mini/).
Chạy:
    .venv-st1\\Scripts\\python.exe stretch/nuscenes_project.py --dataroot D:/data/nuscenes
Ghi results/stretch_ST1.json và results/stretch_ST1.png. Không commit dữ liệu nuScenes.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

LAB = Path(__file__).resolve().parents[1]
RES = LAB / "results"


def T_from(rec) -> np.ndarray:
    """4×4 từ bản ghi có 'rotation' (quaternion w, x, y, z) và 'translation'."""
    from pyquaternion import Quaternion
    T = np.eye(4)
    T[:3, :3] = Quaternion(rec["rotation"]).rotation_matrix
    T[:3, 3] = rec["translation"]
    return T


def inv_T(T) -> np.ndarray:
    R, t = T[:3, :3], T[:3, 3]
    Ti = np.eye(4)
    Ti[:3, :3] = R.T
    Ti[:3, 3] = -R.T @ t
    return Ti


def project(K, T_cam_lidar, P_L, w, h):
    P = P_L @ T_cam_lidar[:3, :3].T + T_cam_lidar[:3, 3]
    valid = P[:, 2] > 1.0
    uv = np.full((len(P), 2), np.nan)
    uv[valid] = (P[valid] @ K.T)[:, :2] / P[valid, 2:3]
    inside = valid & (uv[:, 0] >= 0) & (uv[:, 0] < w) & (uv[:, 1] >= 0) & (uv[:, 1] < h)
    return uv, inside


def ego_speed(nusc, sd) -> float:
    """Tốc độ (m/s) của xe quanh thời điểm sample_data sd, từ ego pose của frame trước và sau."""
    prev_tok, next_tok = sd["prev"] or sd["token"], sd["next"] or sd["token"]
    a, b = nusc.get("sample_data", prev_tok), nusc.get("sample_data", next_tok)
    pa, pb = nusc.get("ego_pose", a["ego_pose_token"]), nusc.get("ego_pose", b["ego_pose_token"])
    dt = (pb["timestamp"] - pa["timestamp"]) * 1e-6
    return float(np.linalg.norm(np.subtract(pb["translation"], pa["translation"])[:2]) / dt) if dt > 0 else 0.0


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--dataroot", required=True)
    ap.add_argument("--n", type=int, default=10)
    args = ap.parse_args()

    from nuscenes.nuscenes import NuScenes
    from nuscenes.utils.data_classes import LidarPointCloud

    nusc = NuScenes(version="v1.0-mini", dataroot=args.dataroot, verbose=False)
    rows = []
    for scene in nusc.scene[: args.n]:
        # sample ở giữa scene
        tok, toks = scene["first_sample_token"], []
        while tok:
            toks.append(tok)
            tok = nusc.get("sample", tok)["next"]
        sample = nusc.get("sample", toks[len(toks) // 2])

        sd_l = nusc.get("sample_data", sample["data"]["LIDAR_TOP"])
        sd_c = nusc.get("sample_data", sample["data"]["CAM_FRONT"])
        T_egoL_L = T_from(nusc.get("calibrated_sensor", sd_l["calibrated_sensor_token"]))
        cs_c = nusc.get("calibrated_sensor", sd_c["calibrated_sensor_token"])
        T_egoC_C = T_from(cs_c)
        K = np.asarray(cs_c["camera_intrinsic"], float)
        T_G_egoL = T_from(nusc.get("ego_pose", sd_l["ego_pose_token"]))
        T_G_egoC = T_from(nusc.get("ego_pose", sd_c["ego_pose_token"]))

        pc = LidarPointCloud.from_file(str(Path(args.dataroot) / sd_l["filename"]))
        P_L = pc.points[:3].T

        T_C_egoC = inv_T(T_egoC_C)
        T_a = T_C_egoC @ T_egoL_L                                   # (a) bỏ qua chuyển động của xe
        T_b = T_C_egoC @ inv_T(T_G_egoC) @ T_G_egoL @ T_egoL_L      # (b) bù ego-motion (slide 49)
        w, h = sd_c["width"], sd_c["height"]
        uv_a, in_a = project(K, T_a, P_L, w, h)
        uv_b, in_b = project(K, T_b, P_L, w, h)
        both = in_a & in_b
        d = np.linalg.norm(uv_a[both] - uv_b[both], axis=1)
        rows.append({
            "scene": scene["name"], "sample_token": sample["token"],
            "dt_cam_minus_lidar_ms": (sd_c["timestamp"] - sd_l["timestamp"]) * 1e-3,
            "speed_mps": ego_speed(nusc, sd_l),
            "ego_shift_m": float(np.linalg.norm((inv_T(T_G_egoC) @ T_G_egoL)[:3, 3])),
            # góc quay của xe giữa lúc LiDAR đo và lúc camera chụp (xoay không giảm theo khoảng cách)
            "ego_yaw_deg": float(np.degrees(np.arctan2(*((inv_T(T_G_egoC) @ T_G_egoL)[[1, 0], 0])))),
            "n_points": int(both.sum()),
            "median_px": float(np.median(d)) if d.size else float("nan"),
            "p95_px": float(np.percentile(d, 95)) if d.size else float("nan"),
        })
        print(rows[-1])

    sp = np.array([r["speed_mps"] for r in rows])
    md = np.array([r["median_px"] for r in rows])
    slope = float(np.polyfit(sp, md, 1)[0]) if len(rows) > 1 else float("nan")
    out = {"version": "v1.0-mini", "samples": rows, "fit_median_px_per_mps": slope,
           "corr_speed_median_px": float(np.corrcoef(sp, md)[0, 1]) if len(rows) > 2 else float("nan")}
    RES.mkdir(exist_ok=True)
    (RES / "stretch_ST1.json").write_text(json.dumps(out, indent=2, ensure_ascii=False), encoding="utf-8")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(6, 3.4))
    ax.scatter(sp, md)
    for r in rows:
        ax.annotate(r["scene"], (r["speed_mps"], r["median_px"]), fontsize=7, xytext=(3, 3), textcoords="offset points")
    ax.set_xlabel("tốc độ xe (m/s)")
    ax.set_ylabel("trung vị ‖uv_a − uv_b‖ (px)")
    ax.set_title("ST1 · Độ chênh khi bỏ qua ego-motion theo tốc độ")
    fig.tight_layout()
    fig.savefig(RES / "stretch_ST1.png", dpi=120)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
