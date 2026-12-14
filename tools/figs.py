import numpy as np, json, os, glob
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

for f in glob.glob("/usr/share/texmf/fonts/opentype/public/lm/lmroman*.otf"): fm.fontManager.addfont(f)
plt.rcParams.update({
    "font.family": "Latin Modern Roman", "mathtext.fontset": "cm", "axes.unicode_minus": False,
    "font.size": 10, "axes.titlesize": 10.5, "axes.labelsize": 10, "legend.fontsize": 8.5,
    "axes.grid": True, "grid.color": "#d9d9d9", "grid.linewidth": 0.6, "axes.linewidth": 0.7,
    "axes.edgecolor": "#262626", "xtick.direction": "in", "ytick.direction": "in",
    "axes.prop_cycle": plt.cycler(color=["#0072BD", "#D95319", "#EDB120", "#7E2F8E", "#77AC30"]),
    "lines.linewidth": 1.4, "legend.framealpha": 0.95, "legend.edgecolor": "#bbbbbb",
    "savefig.bbox": "tight", "savefig.pad_inches": 0.03})
OUT = "report/figs"; os.makedirs(OUT, exist_ok=True)
d = np.load("data/sim.npz"); meta = json.load(open("data/meta.json"))
t = d["t"]; W = 6.3  # text width in inches
def save(fig, name): fig.savefig(f"{OUT}/{name}.pdf"); plt.close(fig)
JL = lambda s: [f"${s}_{i}$" for i in (1, 2, 3)]
a2 = a3 = 0.5

def fkpts(q):
    c1, s1, c2, s2 = np.cos(q[0]), np.sin(q[0]), np.cos(q[1]), np.sin(q[1])
    r = a2*c2 + a3*np.cos(q[1]+q[2])
    return np.array([[0, 0, 0], [a2*c1*c2, a2*s1*c2, a2*s2], [c1*r, s1*r, a2*s2 + a3*np.sin(q[1]+q[2])]])

def Jp(q):
    q1, q2, q3 = q; s1 = a2*np.sin(q2)+a3*np.sin(q2+q3); s2 = a2*np.cos(q2)+a3*np.cos(q2+q3)
    return np.array([[-np.sin(q1)*s2, -np.cos(q1)*s1, -a3*np.cos(q1)*np.sin(q2+q3)],
                     [np.cos(q1)*s2, -np.sin(q1)*s1, -a3*np.sin(q1)*np.sin(q2+q3)], [0, s2, a3*np.cos(q2+q3)]])

def cyl(ax, p0, p1, r, color, n=28, alpha=1.0):
    v = p1 - p0; L = np.linalg.norm(v); v = v/L
    a = np.array([1, 0, 0]) if abs(v[0]) < 0.9 else np.array([0, 1, 0])
    n1 = np.cross(v, a); n1 /= np.linalg.norm(n1); n2 = np.cross(v, n1)
    th = np.linspace(0, 2*np.pi, n); hh = np.array([0, L])
    TH, H = np.meshgrid(th, hh)
    X = p0[0] + v[0]*H + r*(np.cos(TH)*n1[0] + np.sin(TH)*n2[0])
    Y = p0[1] + v[1]*H + r*(np.cos(TH)*n1[1] + np.sin(TH)*n2[1])
    Z = p0[2] + v[2]*H + r*(np.cos(TH)*n1[2] + np.sin(TH)*n2[2])
    ax.plot_surface(X, Y, Z, color=color, shade=True, linewidth=0, antialiased=True, alpha=alpha)
    for p in (p0, p1):
        cap = [p + r*(np.cos(a_)*n1 + np.sin(a_)*n2) for a_ in th]
        ax.add_collection3d(Poly3DCollection([cap], color=color, alpha=alpha, linewidth=0))

def arrow(ax, p, v, lab, col="k", L=0.22):
    ax.quiver(*p, *(v*L), color=col, arrow_length_ratio=0.18, linewidth=1.3, zorder=100)
    q = p + v*L*1.18; ax.text(*q, lab, fontsize=11, color=col, zorder=101)

# ---------------- Fig 1.1 robot schematic ----------------
def fig_robot():
    q = np.array([0.55, 0.65, -1.15]); P = fkpts(q)
    fig = plt.figure(figsize=(W*0.85, W*0.66)); ax = fig.add_axes([0, 0, 1, 1], projection="3d")
    xs, ys = np.meshgrid(np.linspace(-0.45, 0.85, 2), np.linspace(-0.45, 0.85, 2))
    ax.plot_surface(xs, ys, np.full_like(xs, -0.42), color="#b7b7b7", alpha=0.6, linewidth=0)
    cyl(ax, np.array([0, 0, -0.42]), np.array([0, 0, -0.12]), 0.07, "#8c8c8c")
    c1, s1 = np.cos(q[0]), np.sin(q[0]); z1 = np.array([s1, -c1, 0])
    cyl(ax, np.array([0, 0, -0.12]), np.array([0, 0, 0.0]), 0.1, "#b5413a")
    cyl(ax, -0.12*z1, 0.12*z1, 0.1, "#b5413a")
    cyl(ax, P[0], P[1], 0.045, "#7a7a7a")
    cyl(ax, P[1]-0.11*z1, P[1]+0.11*z1, 0.085, "#b5413a")
    cyl(ax, P[1], P[2], 0.04, "#7a7a7a")
    ax.scatter(*P[2], s=30, color="k", depthshade=False)
    arrow(ax, np.array([0, 0, 0.1]), np.array([0, 0, 1.0]), r"$z_0$", L=0.3)
    arrow(ax, np.array([0.1, 0, 0]), np.array([1.0, 0, 0]), r"$x_0$", L=0.3)
    arrow(ax, P[0] - 0.12*z1, -z1, r"$z_1$", "#0072BD", L=0.3)
    arrow(ax, P[1] + 0.12*z1, z1, r"$z_2$", "#0072BD", L=0.3)
    ax.text(*(0.5*(P[0]+P[1]) + np.array([0, 0, 0.1])), r"$a_2$", fontsize=11, zorder=101)
    ax.text(*(0.5*(P[1]+P[2]) + np.array([0, 0, 0.07])), r"$a_3$", fontsize=11)
    ax.text(*(P[2] + np.array([0.03, 0, 0.05])), r"$p_e$", fontsize=11)
    ax.text(0.10, 0.12, -0.20, r"$q_1$", fontsize=11, color="#D95319")
    ax.text(*(P[0] + np.array([0.16, -0.12, 0.13])), r"$q_2$", fontsize=11, color="#D95319", zorder=101)
    ax.text(*(P[1] + np.array([-0.05, 0.0, 0.18])), r"$q_3$", fontsize=11, color="#D95319", zorder=101)
    ax.set_box_aspect((1.3, 1.3, 0.95), zoom=1.12); ax.set_xlim(-0.35, 0.8); ax.set_ylim(-0.35, 0.8); ax.set_zlim(-0.42, 0.5)
    ax.view_init(22, -62); ax.set_axis_off()
    save(fig, "robot_schematic")

# ---------------- Ch2: workspace & singularities ----------------
def fig_workspace():
    g = np.linspace(-np.pi, np.pi, 45); Q1, Q2, Q3 = np.meshgrid(g, g, g, indexing="ij")
    r = a2*np.cos(Q2) + a3*np.cos(Q2+Q3)
    X, Y, Z = np.cos(Q1)*r, np.sin(Q1)*r, a2*np.sin(Q2) + a3*np.sin(Q2+Q3)
    fig = plt.figure(figsize=(W, W*0.46))
    ax = fig.add_subplot(1, 2, 1, projection="3d")
    sel = np.random.default_rng(0).choice(X.size, 9000, replace=False)
    ax.scatter(X.ravel()[sel], Y.ravel()[sel], Z.ravel()[sel], s=0.6, c=Z.ravel()[sel], cmap="Blues", alpha=0.5, depthshade=False)
    ax.set_title("(a) Reachable workspace (sampled DK)"); ax.view_init(30, 45)
    ax.set_xlabel("$x$ [m]"); ax.set_ylabel("$y$ [m]"); ax.set_zlabel("$z$ [m]"); ax.set_box_aspect((1, 1, 1))
    ax = fig.add_subplot(1, 2, 2, projection="3d")
    th, ph = np.meshgrid(np.linspace(-np.pi, np.pi, 40), np.linspace(-np.pi/2, np.pi/2, 22))
    ax.plot_wireframe(np.cos(ph)*np.cos(th), np.cos(ph)*np.sin(th), np.sin(ph), color="#D95319", linewidth=0.35, alpha=0.6)
    zz = np.linspace(-1, 1, 50); ax.plot(0*zz, 0*zz, zz, color="#77AC30", linewidth=3, label="Shoulder ($x=y=0$)")
    ax.plot([0], [0], [0], "o", color="#7E2F8E", ms=7, label="Elbow folded ($q_3=\\pi$)")
    ax.plot([], [], color="#D95319", label="Elbow extended ($q_3=0$)")
    ax.legend(loc="upper left", fontsize=7.5); ax.set_title("(b) Kinematic singularities"); ax.view_init(25, 45)
    ax.set_xlabel("$x$ [m]"); ax.set_ylabel("$y$ [m]"); ax.set_zlabel("$z$ [m]"); ax.set_box_aspect((1, 1, 1))
    plt.tight_layout(); save(fig, "workspace_singularities")

QS = np.array([[0, np.pi/4, -np.pi/2], [0, -np.pi/6, np.pi/2], [np.pi/3, np.pi/6, -np.pi/2], [-np.pi/4, np.pi/3, -np.pi/2],
               [np.pi/6, np.pi/4, -np.pi/3], [-np.pi/3, 0, -np.pi/3], [2*np.pi/3, np.pi/6, -2*np.pi/3], [-2*np.pi/3, -np.pi/6, 2*np.pi/3],
               [0, np.pi/6, 0.15], [np.pi/2, -np.pi/6, -0.15], [0, np.pi/4, np.pi/2-0.15], [-np.pi/2, np.pi/3, -np.pi+0.20]])
def manip_data():
    R = []
    for q in QS:
        U, S, _ = np.linalg.svd(Jp(q)); R.append(dict(q=q, U=U, sv=S, sf=1/S, w=np.prod(S), k=S[0]/S[-1], P=fkpts(q)))
    return R

def fig_ellipsoids(kind):
    R = manip_data(); scaleV = 0.45/max(r["sv"].max() for r in R)
    scaleF = 0.40/np.median([r["sf"].max() for r in R]); cap = 0.75
    col = "#2673D9" if kind == "v" else "#D94026"
    for g, idx in enumerate([range(0, 6), range(6, 12)]):
        fig = plt.figure(figsize=(W, W*0.80))
        for j, i in enumerate(idx):
            r = R[i]; ax = fig.add_subplot(2, 3, j+1, projection="3d")
            semi = r["sv"] if kind == "v" else r["sf"]; sc = scaleV if kind == "v" else scaleF
            rad = np.minimum(semi*sc, cap); pe = r["P"][-1]
            u, v = np.meshgrid(np.linspace(0, 2*np.pi, 30), np.linspace(0, np.pi, 16))
            pts = np.stack([np.cos(u)*np.sin(v), np.sin(u)*np.sin(v), np.cos(v)], -1) @ (r["U"] @ np.diag(rad)).T
            ax.plot_surface(pe[0]+pts[..., 0], pe[1]+pts[..., 1], pe[2]+pts[..., 2], color=col, alpha=0.33, linewidth=0, shade=True)
            ax.plot([0, 0], [0, 0], [-1.15, 0], "--", color="#999999", lw=0.8)
            ax.plot(*r["P"].T, "-o", color="#262626", lw=2, ms=3)
            ax.scatter(*pe, marker="*", s=40, color="#1abf33", depthshade=False, zorder=5)
            for k in range(3):
                vv = r["U"][:, k]*rad[k]; ax.plot(*np.stack([pe-vv, pe+vv]).T, color=col, lw=0.9)
            ax.set_xlim(-1.0, 1.0); ax.set_ylim(-1.0, 1.0); ax.set_zlim(-1.0, 1.0); ax.set_box_aspect((1, 1, 1), zoom=1.25)
            ax.view_init(25, 135); ax.tick_params(labelsize=6, pad=0)
            capt = " [capped]" if (semi*sc > cap).any() else ""
            ax.set_title(f"Config {i+1}{capt}\n$w$={r['w']:.3f}, $\\kappa$={r['k']:.1f}", fontsize=8, pad=0)
        plt.tight_layout(pad=0.3); save(fig, f"ellips_{kind}_{g+1}")
    return R

# ---------------- Ch3 trajectory ----------------
def fig_traj():
    Pg = d["Pg"]; s = d["s_geom"]; Ll = meta["L_line"]; Ls = meta["S_spline"]
    m1 = s <= Ll; m2 = (s > Ll) & (s <= Ll+Ls); m3 = s > Ll+Ls
    fig = plt.figure(figsize=(W*0.82, W*0.62)); ax = fig.add_subplot(projection="3d")
    ax.plot(*Pg[m1].T, color="#0072BD", lw=2.2, label="Straight line ($P_1\\to P_2$)")
    ax.plot(*Pg[m2].T, color="#D95319", lw=2.2, label="$C^2$ cubic spline ($P_2\\to P_{10}$)")
    ax.plot(*Pg[m3].T, color="#77AC30", lw=2.2, label="Circular arc ($P_{10}\\to P_{12}$)")
    TP = d["TaskPoints"]; ax.scatter(*TP, s=18, color="k", depthshade=False, label="Waypoints $P_1$–$P_{12}$")
    for i in range(12): ax.text(TP[0, i]+0.01, TP[1, i], TP[2, i]+0.02, f"$P_{{{i+1}}}$", fontsize=7.5)
    VP = d["virtual_pts"]; ax.scatter(*VP, s=26, marker="s", color="m", depthshade=False, label="Virtual knots")
    ax.set_xlabel("$x$ [m]"); ax.set_ylabel("$y$ [m]"); ax.set_zlabel("$z$ [m]"); ax.view_init(25, -35)
    ax.set_box_aspect((np.ptp(Pg[:, 0]), np.ptp(Pg[:, 1]), np.ptp(Pg[:, 2]))); ax.legend(loc="upper left", fontsize=7.5)
    save(fig, "traj3d")
    fig, ax = plt.subplots(figsize=(W, W*0.36))
    ax.plot(s, d["kap"], "k", lw=1.5)
    ax.axvline(Ll, ls="--", color="#0072BD", lw=1); ax.axvline(Ll+Ls, ls="--", color="#77AC30", lw=1)
    ax.text(Ll+0.02, ax.get_ylim()[1]*0.9, "$P_2$", color="#0072BD"); ax.text(Ll+Ls+0.02, ax.get_ylim()[1]*0.9, "$P_{10}$", color="#77AC30")
    ax.set_xlabel("Arc length $s$ [m]"); ax.set_ylabel("$\\kappa(s)$ [1/m]"); ax.set_xlim(0, s[-1])
    save(fig, "curvature")
    for tag, (S, DS, DDS, Y, V, A) in {"qtl": ("s_t", "ds_t", "dds_t", "Yd", "Vd", "Ad"), "ttl": ("s_z", "ds_z", "dds_z", "Yz", "Vz", "Az")}.items():
        tt = d["t_tr"]
        fig, axs = plt.subplots(3, 1, figsize=(W, W*0.62), sharex=True)
        axs[0].plot(tt, d[S], color="#0072BD"); axs[0].set_ylabel("$s(t)$ [m]")
        axs[1].plot(tt, d[DS], color="#77AC30"); axs[1].set_ylabel("$\\dot s(t)$ [m/s]")
        axs[2].plot(tt, d[DDS], color="#D95319"); axs[2].set_ylabel("$\\ddot s(t)$ [m/s$^2$]"); axs[2].set_xlabel("Time [s]")
        axs[2].set_xlim(0, 18); fig.align_ylabels(); plt.tight_layout(); save(fig, f"timing_{tag}")
        fig, axs = plt.subplots(3, 1, figsize=(W, W*0.72), sharex=True)
        for ax, key, lab, u in zip(axs, (Y, V, A), ("p", "\\dot p", "\\ddot p"), ("m", "m/s", "m/s$^2$")):
            ax.plot(tt, d[key]); ax.set_ylabel(f"${lab}(t)$ [{u}]")
            ax.legend([f"${lab}_x$", f"${lab}_y$", f"${lab}_z$"], loc="upper right", ncol=3)
        axs[2].set_xlabel("Time [s]"); axs[2].set_xlim(0, 18); fig.align_ylabels(); plt.tight_layout(); save(fig, f"cart_{tag}")

# ---------------- generic plotting helpers ----------------
def plot_q_qd(n, name, tmax=20, qdd=False):
    q = d[n+"__q"]; tv = t[:len(q)]
    rows = 3 if qdd else 2
    fig, axs = plt.subplots(rows, 1, figsize=(W, W*(0.30*rows+0.04)), sharex=True)
    axs[0].plot(tv, q); axs[0].set_ylabel("$q$ [rad]"); axs[0].legend(JL("q"), ncol=3, loc="best")
    axs[1].plot(tv, d[n+"__qd"]); axs[1].set_ylabel("$\\dot q$ [rad/s]"); axs[1].legend(JL("\\dot q"), ncol=3, loc="best")
    if qdd:
        axs[2].plot(tv, d[n+"__qdd"]); axs[2].set_ylabel("$\\ddot q$ [rad/s$^2$]"); axs[2].legend(JL("\\ddot q"), ncol=3)
    axs[-1].set_xlabel("Time [s]"); axs[-1].set_xlim(0, tmax); fig.align_ylabels(); plt.tight_layout(); save(fig, name)

def plot_err(v, tv, name, unit, sym, comps=("x", "y", "z"), log=True, zoom=None):
    fig, axs = plt.subplots(1, 2, figsize=(W, W*0.34))
    axs[0].plot(tv, v); axs[0].set_ylabel(f"${sym}$ [{unit}]"); axs[0].legend([f"${sym}_{c}$" for c in comps], ncol=1, loc="best")
    nrm = np.linalg.norm(v, axis=1)
    axs[1].plot(tv, nrm, color="#A2142F"); axs[1].set_ylabel(f"$\\|{sym}\\|$ [{unit}]")
    if log: axs[1].set_yscale("log"); axs[1].set_ylim(max(nrm.min(), 1e-9), nrm.max()*2)
    for ax in axs: ax.set_xlabel("Time [s]"); ax.set_xlim(0, tv[-1])
    if zoom: axs[0].set_xlim(*zoom)
    plt.tight_layout(); save(fig, name)

def plot_tau(n, name):
    tau = d[n+"__tau"]; fig, ax = plt.subplots(figsize=(W, W*0.36))
    ax.plot(t, tau); ax.set_ylabel("$\\tau$ [N m]"); ax.set_xlabel("Time [s]"); ax.legend(JL("\\tau"), ncol=3, loc="lower right"); ax.set_xlim(0, 20); ax.set_ylim(-215, 215)
    ax.axhline(200, ls=":", color="k", lw=0.8); ax.axhline(-200, ls=":", color="k", lw=0.8)
    ins = ax.inset_axes([0.50, 0.56, 0.47, 0.36]); m = t >= 3; ins.plot(t[m], tau[m], lw=1); ins.set_xlim(3, 20)
    ins.tick_params(labelsize=7); ins.set_title("detail $t\\geq 3$ s", fontsize=7.5, pad=2)
    plt.tight_layout(); save(fig, name)

# ---------------- Ch4 / Ch5 ----------------
def fig_clik():
    plot_q_qd("inv", "inv_qqd"); plot_err(d["inv__e"], t, "inv_e", "m", "e"); plot_err(d["inv__ed"], t, "inv_ed", "m/s", "\\dot e")
    tv = t[:len(d["transpose__q"])]
    plot_q_qd("transpose", "tr_qqd", tmax=5); plot_err(d["transpose__e"], tv, "tr_e", "m", "e")
    plot_q_qd("acc", "acc_qqd", qdd=True)
    plot_err(d["acc__e"], t, "acc_e", "m", "e"); plot_err(d["acc__ed"], t, "acc_ed", "m/s", "\\dot e"); plot_err(d["acc__edd"], t, "acc_edd", "m/s$^2$", "\\ddot e")
    plot_q_qd("pinv", "pinv_qqd")
    fig, axs = plt.subplots(2, 1, figsize=(W, W*0.62), sharex=True)
    hh = axs[0].plot(t, d["pinv__qN"]); axs[0].set_ylabel("$\\dot q_0$ [rad/s]"); axs[0].legend(hh, [f"$\\dot q_{{0,{i}}}$" for i in (1,2,3)], ncol=3)
    axs[1].plot(t, d["pinv__self"]); axs[1].set_ylabel("$(I-J^\\dagger J)\\dot q_0$ [rad/s]"); axs[1].set_xlabel("Time [s]"); axs[1].set_xlim(0, 20)
    axs[1].legend([f"comp. {i}" for i in (1, 2, 3)], ncol=3); axs[1].set_ylim(-5, 5)
    fig.align_ylabels(); plt.tight_layout(); save(fig, "pinv_null")
    plot_err(d["pinv__e"], t, "pinv_e", "m", "e", comps=("x", "y"))
    fig, ax = plt.subplots(figsize=(W, W*0.34)); ax.plot(t, d["pinv__w"], color="#7E2F8E")
    ax.set_ylabel("$G(q)=\\sqrt{\\det(J J^T)}$"); ax.set_xlabel("Time [s]"); ax.set_xlim(0, 20); plt.tight_layout(); save(fig, "pinv_w")
    # transpose: 3D approach to P12
    fig = plt.figure(figsize=(W*0.6, W*0.48)); ax = fig.add_subplot(projection="3d"); ye = d["transpose__ye"]
    ax.plot(*ye.T, color="#0072BD"); ax.scatter(*ye[0], color="k", s=14); ax.scatter(0.2, 0.24, 0.3, color="#A2142F", marker="*", s=60)
    ax.text(0.2, 0.24, 0.33, "$P_{12}$"); ax.set_xlabel("$x$"); ax.set_ylabel("$y$"); ax.set_zlabel("$z$"); save(fig, "tr_path")

def fig_dyn():
    for n in ("adaptive", "robust", "taskspace"):
        plot_q_qd(n, f"{n}_qqd"); plot_tau(n, f"{n}_tau")
        if n == "taskspace":
            plot_err(d[n+"__e"], t, f"{n}_e", "m", "e"); plot_err(d[n+"__ed"], t, f"{n}_ed", "m/s", "\\dot e", log=False)
        else:
            plot_err(d[n+"__e"], t, f"{n}_e", "rad", "\\tilde q", comps=("1", "2", "3"))
            plot_err(d[n+"__ed"], t, f"{n}_ed", "rad/s", "\\dot{\\tilde q}", comps=("1", "2", "3"), log=False)
    fig, ax = plt.subplots(figsize=(W, W*0.36)); pi = d["adaptive__pi"]
    ax.plot(t, pi); ax.legend([f"$\\hat\\pi_{i}$" for i in range(1, 6)], ncol=5, loc="upper center"); ax.set_xlabel("Time [s]"); ax.set_ylabel("$\\hat\\pi$"); ax.set_xlim(0, 20)
    plt.tight_layout(); save(fig, "adaptive_pi")
    fig, ax = plt.subplots(figsize=(W, W*0.32)); u = d["robust__u"]
    ax.plot(t, np.linalg.norm(u, axis=1), color="#A2142F"); ax.set_ylabel("$\\|u\\|$"); ax.set_xlabel("Time [s]"); ax.set_xlim(0, 20)
    ax.axhline(2, ls=":", color="k", lw=0.8); ax.text(15, 2.05, "$\\bar\\rho = 2$", fontsize=9); plt.tight_layout(); save(fig, "robust_u")

# ---------------- Ch6 comparison ----------------
def fig_cmp():
    Yd = d["Yd"]; idx = np.minimum(np.arange(len(t)), len(Yd)-1)
    fig, axs = plt.subplots(1, 2, figsize=(W, W*0.40))
    for n, lab in [("inv", "CLIK $J^{-1}$"), ("acc", "CLIK 2nd order"), ("pinv", "CLIK $J^\\dagger$ ($xy$)")]:
        ye = d[n+"__ye"]; e = (Yd[idx]-ye)[:, :2] if n == "pinv" else Yd[idx]-ye
        axs[0].semilogy(t, np.linalg.norm(e, axis=1), label=lab)
    axs[0].set_title("(a) Kinematic inversion"); axs[0].set_ylim(1e-9, 3)
    for n, lab, c in [("adaptive", "Adaptive", "#7E2F8E"), ("robust", "Robust", "#77AC30"), ("taskspace", "Task-space ID + I", "#A2142F")]:
        e = Yd[idx]-d[n+"__ye"]; axs[1].semilogy(t, np.linalg.norm(e, axis=1), label=lab, color=c)
    axs[1].set_title("(b) Dynamic control"); axs[1].set_ylim(1e-5, 3)
    for ax in axs: ax.set_xlabel("Time [s]"); ax.set_ylabel("$\\|y_d - k(q)\\|$ [m]"); ax.legend(loc="upper right"); ax.set_xlim(0, 20)
    plt.tight_layout(); save(fig, "cmp_err")
    M = json.load(open("data/metrics.json"))
    fig, axs = plt.subplots(1, 3, figsize=(W, W*0.33)); names = ["adaptive", "robust", "taskspace"]; labs = ["Adaptive", "Robust", "Task-sp."]
    cols = ["#7E2F8E", "#77AC30", "#A2142F"]
    for ax, key, tt_ in zip(axs, ["e_rms_ss", "tau_rms_ss", "sat_pct"], ["RMS $\\|e\\|$, $t\\geq2$ s [m]", "RMS $\\|\\tau\\|$, $t\\geq2$ s [N m]", "Saturated samples [%]"]):
        ax.bar(labs, [M[n][key] for n in names], color=cols); ax.set_title(tt_, fontsize=9); ax.tick_params(axis="x", labelsize=8)
    plt.tight_layout(); save(fig, "cmp_bars")

fig_robot(); fig_workspace(); R = fig_ellipsoids("v"); fig_ellipsoids("f"); fig_traj(); fig_clik(); fig_dyn(); fig_cmp()
json.dump([dict(q=r["q"].tolist(), w=r["w"], k=r["k"], sv=r["sv"].tolist()) for r in R], open("data/manip.json", "w"), indent=1)
print(sorted(os.listdir(OUT)))
