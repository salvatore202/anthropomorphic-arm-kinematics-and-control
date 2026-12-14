import sys, json, numpy as np
DD = sys.argv[1] if len(sys.argv) > 1 else "data"
src = open(sys.argv[0].replace("figs2.py", "figs.py")).read()
src = src.replace('d = np.load("data/sim.npz"); meta = json.load(open("data/meta.json"))',
                  'd = np.load(DD + "/sim.npz"); meta = json.load(open(DD + "/meta.json"))')
src = src.split("fig_robot(); fig_workspace()")[0]
exec(src)
P0 = np.array([245/48,397/480,97/480,5/8,733/120,103/240,1063/240,2943/80,981/80,1]); DP = np.array([1/4,1/8,1/8,1/4,1/2,1/4,1/4,981/200,981/200,0])
PT = P0 + 5*DP
# dexterity
fig, ax = plt.subplots(figsize=(W, W*0.34)); ax.plot(t, d["pinv__w"], color="#7E2F8E")
ax.set_ylabel("$G(q)=\\sqrt{\\det(J_{xy} J_{xy}^T)}$"); ax.set_xlabel("Time [s]"); ax.set_xlim(0, 20); plt.tight_layout(); save(fig, "pinv_w")
# adaptive parameters: normalised estimate / true value
pi = d["adaptive__pi"]
fig, axs = plt.subplots(1, 2, figsize=(W, W*0.40))
cols = plt.rcParams["axes.prop_cycle"].by_key()["color"] + ["#4DBEEE", "#A2142F", "#000000", "#999999", "#FF00FF"]
for i in range(7): axs[0].plot(t, pi[:, i], color=cols[i], label=f"$\\hat\\pi_{{{i+1}}}$"); axs[0].axhline(PT[i], ls=":", color=cols[i], lw=0.9)
axs[0].set_title("Inertial parameters (dotted: true values)"); axs[0].legend(ncol=4, fontsize=7.5, loc="upper right")
for i in (7, 8, 9):
    axs[1].plot(t, pi[:, i] if i < 9 else pi[:, i]*10, color=cols[i], label=f"$\\hat\\pi_{{{i+1}}}$" + (" $\\times10$" if i == 9 else ""))
    axs[1].axhline(PT[i] if i < 9 else PT[i]*10, ls=":", color=cols[i], lw=0.9)
axs[1].set_title("Gravity and friction parameters"); axs[1].legend(fontsize=7.5, loc="center right")
for ax in axs: ax.set_xlabel("Time [s]"); ax.set_xlim(0, 20)
plt.tight_layout(); save(fig, "adaptive_pi")
# robust u
fig, ax = plt.subplots(figsize=(W, W*0.32)); u = d["robust__u"]
ax.plot(t, np.linalg.norm(u, axis=1), color="#A2142F"); ax.set_ylabel("$\\|u\\|$"); ax.set_xlabel("Time [s]"); ax.set_xlim(0, 20)
ax.axhline(42, ls=":", color="k", lw=0.8); ax.text(15, 39.5, "$\\bar\\rho = 42$", fontsize=9); ax.set_ylim(0, 45); plt.tight_layout(); save(fig, "robust_u")
# task space: with vs without integral action
Yd = d["Yd"]; idx = np.minimum(np.arange(len(t)), len(Yd)-1)
fig, axs = plt.subplots(1, 2, figsize=(W, W*0.38))
for n, lab, c in [("taskspace_noI", "$K_I=0$", "#D95319"), ("taskspace", "$K_I=60\\,I$", "#0072BD")]:
    e = Yd[idx] - d[n+"__ye"]; axs[0].plot(t, np.linalg.norm(e, axis=1), color=c, label=lab); axs[1].semilogy(t, np.linalg.norm(e, axis=1), color=c, label=lab)
axs[0].set_ylabel("$\\|e\\|$ [m]"); axs[1].set_ylabel("$\\|e\\|$ [m] (log)"); axs[1].set_ylim(1e-5, 0.2)
for ax in axs: ax.set_xlabel("Time [s]"); ax.set_xlim(0, 20); ax.legend(loc="lower right" if ax is axs[1] else "upper left")
plt.tight_layout(); save(fig, "taskspace_integral")
# comparison
fig, axs = plt.subplots(1, 2, figsize=(W, W*0.40))
for n, lab in [("inv", "CLIK $J^{-1}$"), ("transpose", "CLIK $J^{T}$"), ("acc", "CLIK 2nd order"), ("pinv", "CLIK $J^\\dagger$ ($xy$)")]:
    ye = d[n+"__ye"]; e = (Yd[idx]-ye)[:, :2] if n == "pinv" else Yd[idx]-ye
    axs[0].semilogy(t, np.maximum(np.linalg.norm(e, axis=1), 1e-12), label=lab)
axs[0].set_title("(a) Kinematic inversion"); axs[0].set_ylim(1e-8, 0.1)
for n, lab, c in [("adaptive", "Adaptive", "#7E2F8E"), ("robust", "Robust", "#77AC30"), ("taskspace", "Task-space ID + I", "#A2142F")]:
    e = Yd[idx]-d[n+"__ye"]; axs[1].semilogy(t, np.maximum(np.linalg.norm(e, axis=1), 1e-12), label=lab, color=c)
axs[1].set_title("(b) Dynamic control (payload 5 kg)"); axs[1].set_ylim(1e-6, 0.1)
for ax in axs: ax.set_xlabel("Time [s]"); ax.set_ylabel("$\\|y_d - k(q)\\|$ [m]"); ax.legend(loc="lower left", fontsize=7.5); ax.set_xlim(0, 20)
plt.tight_layout(); save(fig, "cmp_err")
M = json.load(open(DD + "/metrics.json"))
fig, axs = plt.subplots(1, 3, figsize=(W, W*0.33)); names = ["adaptive", "robust", "taskspace"]; labs = ["Adaptive", "Robust", "Task-sp."]
colsb = ["#7E2F8E", "#77AC30", "#A2142F"]
for ax, key, tt_, sc in zip(axs, ["e_max_all", "e_rms_all", "e_final"], ["max $\\|e\\|$ [mm]", "RMS $\\|e\\|$ [mm]", "final $\\|e\\|$ [mm]"], [1e3, 1e3, 1e3]):
    ax.bar(labs, [M[n][key]*sc for n in names], color=colsb); ax.set_title(tt_, fontsize=9); ax.tick_params(axis="x", labelsize=8)
plt.tight_layout(); save(fig, "cmp_bars")
print("ok")
