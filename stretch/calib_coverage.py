"""Stretch ST3: RMS tái chiếu so với sai số f khi bàn cờ phủ ít hoặc phủ đều ảnh. Xem docs/STRETCH.md.

Mô phỏng:
  * Camera thật: ảnh 1280×720, f = 800 px (fx = fy), (cx, cy) = (640, 360), méo xuyên tâm k1 = −0,10 (với −0,25 mô hình méo bị gập trước khi tới góc ảnh).
  * Bàn cờ 8×6 góc trong, ô 4 cm. Mỗi lần chụp có pose riêng; góc bàn cờ đo được có nhiễu Gauss σ = 0,3 px.
  * Hai cách chụp, mỗi cách 12 ảnh:
      - "center": bàn cờ luôn ở giữa ảnh, gần song song mặt ảnh (nghiêng ≤ 5°), khoảng cách 0,9–1,1 m.
      - "full":   bàn cờ rải khắp ảnh tới sát mép, nghiêng tới 35°, khoảng cách 0,6–1,2 m.
  * Ước lượng (f, cx, cy, k1) cùng pose 6 bậc tự do của từng ảnh bằng Levenberg–Marquardt (Jacobian số).
    Giá trị khởi tạo: f lệch 10 %, (cx, cy) ở tâm ảnh, k1 = 0, pose thật cộng nhiễu (≈ 3°, 3 cm), thay cho bước
    khởi tạo bằng homography của OpenCV.
  * Lặp Monte Carlo 20 lần mỗi cách. Ngoài RMS tái chiếu trên chính các góc bàn cờ, đo thêm sai số chiếu trên một lưới
    hướng nhìn phủ cả ảnh: đây mới là sai số khi dùng camera thật.

Chạy: python stretch/calib_coverage.py   (ghi results/stretch_ST3.json và results/stretch_ST3.png)
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

LAB = Path(__file__).resolve().parents[1]
RES = LAB / "results"

W, H = 1280, 720
TRUE = np.array([800.0, 640.0, 360.0, -0.10])  # f, cx, cy, k1
NX, NY, SQ = 8, 6, 0.04
BOARD = np.array([[i * SQ, j * SQ, 0.0] for j in range(NY) for i in range(NX)])
BOARD -= BOARD.mean(axis=0)
SIGMA = 0.3
N_VIEWS = 12


def rodrigues(r) -> np.ndarray:
    th = np.linalg.norm(r)
    if th < 1e-12:
        return np.eye(3)
    k = r / th
    Kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(th) * Kx + (1 - np.cos(th)) * Kx @ Kx


def project(intr, rvec, tvec, P) -> np.ndarray:
    f, cx, cy, k1 = intr
    Pc = P @ rodrigues(rvec).T + tvec
    x, y = Pc[:, 0] / Pc[:, 2], Pc[:, 1] / Pc[:, 2]
    s = 1 + k1 * (x * x + y * y)
    return np.column_stack([f * s * x + cx, f * s * y + cy])


def make_views(kind: str, rng) -> list[tuple[np.ndarray, np.ndarray]]:
    views = []
    while len(views) < N_VIEWS:
        if kind == "center":
            Z = rng.uniform(0.9, 1.1)
            tilt = np.radians(5.0)
            u0, v0 = rng.uniform(-60, 60) + W / 2, rng.uniform(-40, 40) + H / 2
        else:
            Z = rng.uniform(0.6, 1.2)
            tilt = np.radians(35.0)
            u0, v0 = rng.uniform(0.12, 0.88) * W, rng.uniform(0.15, 0.85) * H
        rvec = np.array([rng.uniform(-tilt, tilt), rng.uniform(-tilt, tilt), rng.uniform(-0.2, 0.2)])
        tvec = np.array([(u0 - TRUE[1]) / TRUE[0] * Z, (v0 - TRUE[2]) / TRUE[0] * Z, Z])
        uv = project(TRUE, rvec, tvec, BOARD)
        if np.all((uv[:, 0] > 5) & (uv[:, 0] < W - 5) & (uv[:, 1] > 5) & (uv[:, 1] < H - 5)):
            views.append((rvec, tvec))
    return views


def residuals(params, obs) -> np.ndarray:
    intr = params[:4]
    res = []
    for i, uv in enumerate(obs):
        p = params[4 + 6 * i: 10 + 6 * i]
        res.append((project(intr, p[:3], p[3:], BOARD) - uv).ravel())
    return np.concatenate(res)


def levenberg_marquardt(x0, obs, iters=100):
    x = x0.copy()
    r = residuals(x, obs)
    lam = 1e-3
    steps = np.array([1e-3, 1e-3, 1e-3, 1e-6] + [1e-6] * (len(x) - 4))
    for _ in range(iters):
        J = np.empty((r.size, x.size))
        for k in range(x.size):
            dx = np.zeros_like(x)
            dx[k] = steps[k]
            J[:, k] = (residuals(x + dx, obs) - r) / steps[k]
        A, g = J.T @ J, J.T @ r
        improved = False
        for _ in range(10):
            step = np.linalg.solve(A + lam * np.diag(np.diag(A)), -g)
            r_new = residuals(x + step, obs)
            if r_new @ r_new < r @ r:
                x, r, lam, improved = x + step, r_new, lam * 0.3, True
                break
            lam *= 10
        if not improved or np.linalg.norm(step[:4]) < 1e-9:
            break
    return x, r, J


def full_image_error(intr) -> float:
    """Sai số chiếu (px) giữa camera ước lượng và camera thật trên lưới hướng nhìn phủ cả ảnh."""
    us, vs = np.meshgrid(np.linspace(20, W - 20, 25), np.linspace(20, H - 20, 15))
    uv_true = np.column_stack([us.ravel(), vs.ravel()])
    # Tìm hướng nhìn (x, y) của từng pixel theo camera thật (đảo méo bằng lặp điểm bất động)
    xd = (uv_true - TRUE[1:3]) / TRUE[0]
    xy = xd.copy()
    for _ in range(50):
        xy = xd / (1 + TRUE[3] * np.sum(xy ** 2, axis=1, keepdims=True))
    P = np.column_stack([xy, np.ones(len(xy))])
    uv_est = project(intr, np.zeros(3), np.zeros(3), P)
    return float(np.sqrt(np.mean(np.sum((uv_est - uv_true) ** 2, axis=1))))


def run_once(kind, rng):
    views = make_views(kind, rng)
    obs = [project(TRUE, r, t, BOARD) + rng.normal(0, SIGMA, (len(BOARD), 2)) for r, t in views]
    x0 = [TRUE[0] * 1.1, W / 2, H / 2, 0.0]
    for r, t in views:
        x0 += list(r + rng.normal(0, 0.05, 3)) + list(t + rng.normal(0, 0.03, 3))
    x, res, J = levenberg_marquardt(np.array(x0), obs)
    dof = res.size - x.size
    s2 = (res @ res) / dof
    cov = s2 * np.linalg.pinv(J.T @ J)
    uv_all = np.concatenate(obs)
    coverage = (np.ptp(uv_all[:, 0]) * np.ptp(uv_all[:, 1])) / (W * H)
    return {"rms_px": float(np.sqrt(np.mean(res ** 2) * 2)),  # RMS của ‖Δuv‖
            "f_est": float(x[0]), "f_err_px": float(x[0] - TRUE[0]), "f_std_px": float(np.sqrt(cov[0, 0])),
            "k1_est": float(x[3]), "cx_err_px": float(x[1] - TRUE[1]), "cy_err_px": float(x[2] - TRUE[2]),
            "full_image_err_px": full_image_error(x[:4]), "coverage_bbox_frac": float(coverage)}, obs


def main() -> int:
    rng = np.random.default_rng(2026)
    out = {"true": {"f": TRUE[0], "cx": TRUE[1], "cy": TRUE[2], "k1": TRUE[3]},
           "setup": {"image": [W, H], "board_corners": [NX, NY], "square_m": SQ, "noise_px": SIGMA,
                     "views_per_calib": N_VIEWS, "trials": 20}, "scenarios": {}}
    example_obs = {}
    for kind in ("center", "full"):
        trials = []
        for _ in range(20):
            res, obs = run_once(kind, rng)
            trials.append(res)
        example_obs[kind] = obs
        agg = lambda k, fn=np.mean: float(fn([t[k] for t in trials]))  # noqa: E731
        out["scenarios"][kind] = {
            "rms_px_mean": agg("rms_px"),
            "abs_f_err_px_mean": float(np.mean([abs(t["f_err_px"]) for t in trials])),
            "abs_f_err_px_max": float(np.max([abs(t["f_err_px"]) for t in trials])),
            "f_std_px_mean": agg("f_std_px"),
            "abs_f_err_pct_mean": float(np.mean([abs(t["f_err_px"]) for t in trials]) / TRUE[0] * 100),
            "abs_k1_err_mean": float(np.mean([abs(t["k1_est"] - TRUE[3]) for t in trials])),
            "full_image_err_px_mean": agg("full_image_err_px"),
            "full_image_err_px_max": agg("full_image_err_px", np.max),
            "coverage_bbox_frac_mean": agg("coverage_bbox_frac"),
            "trials": trials,
        }
    (RES / "stretch_ST3.json").write_text(json.dumps(out, indent=2, ensure_ascii=False), encoding="utf-8")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 3, figsize=(13, 3.6))
    for ax, kind in zip(axes[:2], ("center", "full")):
        for uv in example_obs[kind]:
            ax.plot(uv[:, 0], uv[:, 1], ".", ms=2)
        ax.set_xlim(0, W)
        ax.set_ylim(H, 0)
        ax.set_aspect("equal")
        s = out["scenarios"][kind]
        ax.set_title(f"{kind}: RMS {s['rms_px_mean']:.2f} px, |Δf| {s['abs_f_err_px_mean']:.1f} px", fontsize=9)
    ax = axes[2]
    for kind, c in (("center", "C1"), ("full", "C0")):
        tr = out["scenarios"][kind]["trials"]
        ax.scatter([t["rms_px"] for t in tr], [abs(t["f_err_px"]) for t in tr], color=c, label=kind)
    ax.set_yscale("log")
    ax.set_xlabel("RMS tái chiếu (px)")
    ax.set_ylabel("|Δf| (px)")
    ax.set_title("ST3 · RMS gần như nhau, sai số f thì không", fontsize=9)
    ax.legend(frameon=False)
    fig.tight_layout()
    fig.savefig(RES / "stretch_ST3.png", dpi=120)
    summary = {k: {kk: vv for kk, vv in v.items() if kk != "trials"} for k, v in out["scenarios"].items()}
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
