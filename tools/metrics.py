import numpy as np, json
d = np.load("data/sim.npz"); t = d["t"]; Yd = d["Yd"]
def yd_at(n): k = np.minimum(np.arange(n), len(Yd)-1); return Yd[k]

def settle(en, tv, thr):
    above = np.nonzero(en > thr)[0]
    if len(above) == 0: return 0.0
    i = above[-1] + 1
    return float(tv[i]) if i < len(tv) else float("nan")

M = {}
for n in ["inv", "transpose", "acc", "pinv", "adaptive", "robust", "taskspace"]:
    q = d[n+"__q"]; tv = t[:len(q)]; ye = d[n+"__ye"]
    if n == "transpose": ec = (np.array([0.20, 0.24, 0.30]) - ye)
    elif n == "pinv": ec = (yd_at(len(q)) - ye)[:, :2]
    else: ec = yd_at(len(q)) - ye
    en = np.linalg.norm(ec, axis=1); m = tv >= 2.0
    r = dict(e0=float(en[0]), e_peak=float(en.max()),
             ts_1mm=settle(en, tv, 1e-3), ts_1cm=settle(en, tv, 1e-2),
             e_max_ss=float(en[m].max()), e_rms_ss=float(np.sqrt((en[m]**2).mean())), e_final=float(en[-1]),
             qd_peak=float(np.abs(d[n+"__qd"]).max()))
    if n == "transpose":
        # overshoot in the regulation sense: component-wise sign change of e relative to e0
        e0 = ec[0]; os_ = max(0.0, float(-(ec @ e0 / np.linalg.norm(e0)).min()))
        r["overshoot_m"] = os_
    if n+"__tau" in d.files:
        tau = d[n+"__tau"]
        r.update(tau_peak=[float(v) for v in np.abs(tau).max(0)], sat_pct=float(100*(np.abs(tau) >= 199.999).any(1).mean()),
                 effort=float((tau**2).sum()*1e-3), effort_ss=float((tau[m]**2).sum()*1e-3),
                 tau_rms_ss=float(np.sqrt((tau[m]**2).sum(1).mean())))
        ej = d[n+"__e"]; enj = np.linalg.norm(ej, axis=1)
        r.update(ej_peak=float(enj.max()), ej_rms_ss=float(np.sqrt((enj[m]**2).mean())), ej_final=float(enj[-1]))
    if n == "pinv":
        w = d["pinv__w"]; r.update(w0=float(w[0]), wmax=float(w.max()), wend=float(w[-1]), t_wmax=float(tv[w.argmax()]))
        r["z_dev_max"] = float(np.abs((yd_at(len(q)) - ye)[:, 2]).max())
    if n == "adaptive":
        r["pi_final"] = [float(v) for v in d["adaptive__pi"][-1]]
    M[n] = r
json.dump(M, open("data/metrics.json", "w"), indent=1)
for k, v in M.items(): print(k, json.dumps(v))
