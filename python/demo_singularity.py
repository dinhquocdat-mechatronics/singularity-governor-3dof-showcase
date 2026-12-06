"""Why a fixed damping factor is not enough near a singularity.

Python twin of matlab/demo_singularity.m. The tool point of the 3-joint arm
is asked to move at 0.1 m/s along a straight line that runs out to the edge
of the workspace (arm fully stretched, sigma_min -> 0). Three standard
resolved-rate schemes are compared:

  * PINV       : qdot = pinv(J) * pdot
  * DLS small  : damped least squares, lambda = 1e-3
  * DLS large  : damped least squares, lambda = 5e-2

The method proposed in the paper is NOT included in this repository.

Run:  python demo_singularity.py   (needs numpy and matplotlib)
"""
import numpy as np
import matplotlib.pyplot as plt

# ---------------- parameters (same geometry as the paper) ----------------
L1, L2, d1 = 0.200, 0.180, 0.100          # m
QDOT_MAX = 2.0                             # rad/s, joint-speed limit
SPEED = 0.10                               # m/s, requested tool speed
DT = 1e-3                                  # s
R_END = 0.999*(L1 + L2)                    # stop 0.1 % short of full reach


def fk3(q):
    r = L1*np.cos(q[1]) + L2*np.cos(q[1]+q[2])
    return np.array([r*np.cos(q[0]), r*np.sin(q[0]),
                     d1 + L1*np.sin(q[1]) + L2*np.sin(q[1]+q[2])])


def jac3(q):
    q1, q2, q3 = q
    r = L1*np.cos(q2) + L2*np.cos(q2+q3)
    a = -L1*np.sin(q2) - L2*np.sin(q2+q3)
    b = -L2*np.sin(q2+q3)
    return np.array([[-r*np.sin(q1), a*np.cos(q1), b*np.cos(q1)],
                     [ r*np.cos(q1), a*np.sin(q1), b*np.sin(q1)],
                     [ 0.0,          r,            L2*np.cos(q2+q3)]])


def dls(J, v, lam):
    return J.T @ np.linalg.solve(J @ J.T + lam**2*np.eye(3), v)


def pinv(J, v):
    return np.linalg.pinv(J) @ v


def run(method):
    q = np.array([0.3, 0.6, -1.2])             # bent elbow, well inside
    p0 = fk3(q)
    sh = np.array([0.0, 0.0, d1])               # shoulder position
    u = (p0 - sh) / np.linalg.norm(p0 - sh)     # radial direction -> edge
    S = R_END - np.linalg.norm(p0 - sh)         # path length
    t_end = S/SPEED + 0.3                       # move, then hold
    n = int(t_end/DT) + 1
    log = {k: np.zeros(n) for k in ("t", "qd", "err", "smin")}
    for k in range(n):
        t = k*DT
        J = jac3(q)
        s_ref = min(SPEED*t, S)
        pd = p0 + s_ref*u                       # desired tool point
        ff = SPEED*u if SPEED*t < S else np.zeros(3)
        v = ff + 5.0*(pd - fk3(q))              # CLIK: feed-forward + P term
        qd = method(J, v)
        log["t"][k] = t
        log["qd"][k] = np.max(np.abs(qd))
        log["err"][k] = np.linalg.norm(pd - fk3(q))
        log["smin"][k] = np.linalg.svd(J, compute_uv=False)[-1]
        q = q + qd*DT
    return log


methods = {
    "PINV": lambda J, v: pinv(J, v),
    r"DLS, $\lambda=10^{-3}$": lambda J, v: dls(J, v, 1e-3),
    r"DLS, $\lambda=5\cdot10^{-2}$": lambda J, v: dls(J, v, 5e-2),
}
logs = {name: run(f) for name, f in methods.items()}

if __name__ == "__main__":
    plt.rcParams.update({"font.family": "serif", "font.size": 10,
                         "axes.grid": True, "grid.alpha": 0.3})
    colors = ["#c0392b", "#2c7fb8", "#1a9850"]
    fig, ax = plt.subplots(1, 3, figsize=(11, 3.2), constrained_layout=True)
    for (name, lg), c in zip(logs.items(), colors):
        ax[0].plot(lg["t"], lg["smin"], color=c, label=name)
        ax[1].semilogy(lg["t"], np.maximum(lg["qd"], 1e-4), color=c, label=name)
        ax[2].semilogy(lg["t"], np.maximum(lg["err"]*1e3, 1e-4), color=c, label=name)
        print(f"{name:28s} peak |qdot| = {lg['qd'].max():8.2f} rad/s   "
              f"final error = {lg['err'][-1]*1e3:7.2f} mm   "
              f"min sigma = {lg['smin'].min():.4f}")
    ax[1].axhline(QDOT_MAX, color="k", ls="--", lw=1)
    ax[1].text(0.01, QDOT_MAX*1.15, "joint-speed limit", fontsize=8)
    ax[0].set(title=r"(a) smallest singular value $\sigma_{min}(J)$",
              xlabel="time [s]", ylabel=r"$\sigma_{min}$ [m]")
    ax[1].set(title=r"(b) peak joint speed $\|\dot\theta\|_\infty$",
              xlabel="time [s]", ylabel="rad/s")
    ax[2].set(title="(c) tool-point tracking error", xlabel="time [s]",
              ylabel="mm")
    ax[2].legend(fontsize=8, loc="lower right")
    fig.savefig("../figures/demo_singularity.png", dpi=200)
