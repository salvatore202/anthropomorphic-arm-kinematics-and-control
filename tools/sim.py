"""
Faithful Python re-implementation of the MATLAB/Simulink project
"anthropomorphic-arm-kinematics-and-control" (S. Raiola).
Every parameter, gain and equation is taken from the .m scripts and from the
MATLAB Function blocks / block parameters inside the .slx models.
Solver: ode1 (forward Euler), fixed step 1e-3 s, as in configSet0.xml.
"""
import numpy as np, json, sys, os

OUT = sys.argv[1] if len(sys.argv) > 1 else "data"
os.makedirs(OUT, exist_ok=True)

# ---------------- robot_params.m ----------------
a2 = 0.5; a3 = 0.5
q0 = np.array([-2.3562, 0.7330, -2.0544])  # main_1.mlx: inverse kinematics of P1
T = 18.0; dt = 1e-3                        # main_1.mlx
TSIM = 20.0                                # StopTime of every model (transpose: 5 s)

# ---------------- waypoints (main_1.mlx) ----------------
P = {
 1: [-0.35, -0.35, -0.15], 2: [0.25, -0.35, -0.15], 3: [0.48, -0.24, -0.15],
 4: [0.48, -0.24, 0.075], 5: [0.48, -0.24, 0.30], 6: [0.48, -0.08, 0.15],
 7: [0.48, 0.08, 0.00], 8: [0.48, 0.24, -0.15], 9: [0.48, 0.24, 0.075],
 10: [0.48, 0.24, 0.30], 11: [0.34, 0.24, 0.44], 12: [0.20, 0.24, 0.30]}
P = {k: np.array(v, float) for k, v in P.items()}
TaskPoints = np.stack([P[i] for i in range(1, 13)], 1)
SplinePoints = np.stack([P[i] for i in range(2, 11)], 1)
ETA = 0.35

# ---------------- Trajectory_planning.m ----------------
P1, P2 = P[1], P[2]
L_line = np.linalg.norm(P2 - P1); t_line = (P2 - P1) / L_line; a_line = np.zeros(3)

def circle3(A, B, C):
    AB = B - A; AC = C - A; n = np.cross(AB, AC)
    ex = AB / np.linalg.norm(AB); ez = n / np.linalg.norm(n); ey = np.cross(ez, ex)
    Rt = np.stack([ex, ey, ez], 1)
    b = Rt.T @ AB; c = Rt.T @ AC
    M = np.array([[b[0], b[1]], [c[0], c[1]]])
    rhs = 0.5 * np.array([b[0]**2 + b[1]**2, c[0]**2 + c[1]**2])
    cl = np.linalg.solve(M, rhs)
    center = A + Rt @ np.array([cl[0], cl[1], 0])
    R = np.linalg.norm(A - center)
    qa, qb, qc = (Rt.T @ (X - center) for X in (A, B, C))
    thA, thB, thC = (np.arctan2(v[1], v[0]) for v in (qa, qb, qc))
    dAC = np.mod(thC - thA, 2*np.pi); dAB = np.mod(thB - thA, 2*np.pi)
    if dAB <= dAC + 1e-12: d, dth = 1, dAC
    else: d, dth = -1, np.mod(thA - thC, 2*np.pi)
    return center, R, Rt, thA, d, dth

cC, Rc, Rp, th0, cdir, dTh = circle3(P[10], P[11], P[12])
L_circle = Rc * dTh
t_c10 = Rp @ np.array([cdir*(-np.sin(th0)), cdir*np.cos(th0), 0])
a_c10 = Rp @ np.array([-np.cos(th0)/Rc, -np.sin(th0)/Rc, 0])

def spline_two_virtual(K, d0, dd0, dN, ddN, eta):
    dsK = np.linalg.norm(np.diff(K, axis=1), axis=0); sKn = np.r_[0, np.cumsum(dsK)]
    sA = sKn[0] + eta*(sKn[1]-sKn[0]); sB = sKn[-2] + (1-eta)*(sKn[-1]-sKn[-2])
    sK = np.r_[sKn[0], sA, sKn[1:-1], sB, sKn[-1]]
    nK = len(sK); nS = nK-1; nU = 4*nS
    known = np.full((3, nK), np.nan); known[:, 0] = K[:, 0]; known[:, 2:nK-2] = K[:, 1:-1]; known[:, -1] = K[:, -1]
    A = np.zeros((nU, nU)); B = np.zeros((nU, 3)); r = 0
    A[r, 0] = 1; B[r] = K[:, 0]; r += 1
    h = sK[-1]-sK[-2]; idx = 4*(nS-1) + np.arange(4)
    A[r, idx] = [1, h, h*h, h**3]; B[r] = K[:, -1]; r += 1
    for j in range(1, nK-1):
        hl = sK[j]-sK[j-1]; L = 4*(j-1)+np.arange(4); Rr = 4*j+np.arange(4)
        if np.isnan(known[0, j]):
            A[r, L] = [1, hl, hl*hl, hl**3]; A[r, Rr[0]] = -1; r += 1
        else:
            A[r, L] = [1, hl, hl*hl, hl**3]; B[r] = known[:, j]; r += 1
            A[r, Rr[0]] = 1; B[r] = known[:, j]; r += 1
    for j in range(1, nK-1):
        hl = sK[j]-sK[j-1]; L = 4*(j-1)+np.arange(4); Rr = 4*j+np.arange(4)
        A[r, L] = [0, 1, 2*hl, 3*hl*hl]; A[r, Rr[1]] = -1; r += 1
    for j in range(1, nK-1):
        hl = sK[j]-sK[j-1]; L = 4*(j-1)+np.arange(4); Rr = 4*j+np.arange(4)
        A[r, L] = [0, 0, 2, 6*hl]; A[r, Rr[2]] = -2; r += 1
    A[r, 1] = 1; B[r] = d0; r += 1
    A[r, 2] = 2; B[r] = dd0; r += 1
    A[r, idx] = [0, 1, 2*h, 3*h*h]; B[r] = dN; r += 1
    A[r, idx] = [0, 0, 2, 6*h]; B[r] = ddN; r += 1
    assert r == nU
    C = np.linalg.solve(A, B)
    return sK, C

sK, Cs = spline_two_virtual(SplinePoints, t_line, a_line, t_c10, a_c10, ETA)
S_spline = sK[-1]
S_final = L_line + S_spline + L_circle

def seg(C, k, u):
    c = C[4*k:4*k+4].T
    return (c[:, 0] + c[:, 1]*u + c[:, 2]*u**2 + c[:, 3]*u**3,
            c[:, 1] + 2*c[:, 2]*u + 3*c[:, 3]*u**2, 2*c[:, 2] + 6*c[:, 3]*u)

def eval_spline(s):
    s = min(max(s, sK[0]), sK[-1]); tol = 100*np.finfo(float).eps*max(1, sK[-1])
    k = np.nonzero(s <= sK[1:] + tol)[0]; k = k[0] if len(k) else len(sK)-2
    return seg(Cs, k, s - sK[k])

virtual_pts = np.stack([seg(Cs, 1, sK[2]-sK[1])[0], seg(Cs, len(sK)-3, sK[-2]-sK[-3])[0]], 1)

def path(s):
    if s <= L_line: return P1 + t_line*s, t_line.copy(), np.zeros(3)
    if s <= L_line + S_spline: return eval_spline(s - L_line)
    sg = s - L_line - S_spline; th = th0 + cdir*sg/Rc
    p = cC + Rp @ np.array([Rc*np.cos(th), Rc*np.sin(th), 0])
    dp = Rp @ np.array([cdir*(-np.sin(th)), cdir*np.cos(th), 0])
    ddp = Rp @ np.array([-np.cos(th)/Rc, -np.sin(th)/Rc, 0])
    return p, dp, ddp

def timing(kind):
    t = np.arange(0, T + dt/2, dt)
    if kind == "qtl":
        tau = t/T
        s = S_final*(10*tau**3 - 15*tau**4 + 6*tau**5)
        ds = (S_final/T)*(30*tau**2 - 60*tau**3 + 30*tau**4)
        dds = (S_final/T**2)*(60*tau - 180*tau**2 + 120*tau**3)
    else:
        tc = 0.5; vmax = S_final/(T-tc); amax = vmax/tc
        s = np.where(t <= tc, 0.5*amax*t**2, np.where(t <= T-tc, 0.5*amax*tc**2 + vmax*(t-tc), S_final - 0.5*amax*(T-t)**2))
        ds = np.where(t <= tc, amax*t, np.where(t <= T-tc, vmax, amax*(T-t)))
        dds = np.where(t <= tc, amax, np.where(t <= T-tc, 0.0, -amax))
    return t, s, ds, dds

def cart(t, s, ds, dds):
    Pt = np.zeros((len(t), 3)); V = np.zeros_like(Pt); A = np.zeros_like(Pt)
    for i, si in enumerate(s):
        p, dp, ddp = path(si)
        Pt[i] = p; V[i] = dp*ds[i]; A[i] = dp*dds[i] + ddp*ds[i]**2
    return Pt, V, A

t_tr, s_t, ds_t, dds_t = timing("qtl")
Yd, Vd, Ad = cart(t_tr, s_t, ds_t, dds_t)
t_tz, s_z, ds_z, dds_z = timing("ttl")
Yz, Vz, Az = cart(t_tz, s_z, ds_z, dds_z)

# continuity check
pS0, dpS0, ddpS0 = eval_spline(0.0); pSf, dpSf, ddpSf = eval_spline(S_spline)
cont = dict(P2=[np.linalg.norm(P2-pS0), np.linalg.norm(t_line-dpS0), np.linalg.norm(a_line-ddpS0)],
            P10=[np.linalg.norm(pSf-P[10]), np.linalg.norm(dpSf-t_c10), np.linalg.norm(ddpSf-a_c10)])

# geometric sampling for curvature (as in script: 30/30/100 samples)
s_geom = []; kap = []; Pg = []
for s in np.linspace(0, S_final, 4000):
    p, dp, ddp = path(s); Pg.append(p)
    s_geom.append(s); kap.append(np.linalg.norm(np.cross(dp, ddp))/max(np.linalg.norm(dp)**3, 1e-16))
Pg = np.array(Pg)

def ref(k):  # From Workspace, "Holding final value"
    k = min(k, len(t_tr)-1); return Yd[k], Vd[k], Ad[k]

# ---------------- kinematics (MATLAB Function blocks) ----------------
def fk(q):
    r = a2*np.cos(q[1]) + a3*np.cos(q[1]+q[2])
    return np.array([np.cos(q[0])*r, np.sin(q[0])*r, a2*np.sin(q[1]) + a3*np.sin(q[1]+q[2])])

def joints(q):
    c1, s1 = np.cos(q[0]), np.sin(q[0]); c2, s2 = np.cos(q[1]), np.sin(q[1])
    p1 = np.zeros(3); p2 = a2*np.array([c1*c2, s1*c2, s2]); p3 = fk(q)
    return np.stack([p1, p2, p3])

def J(q):
    q1, q2, q3 = q
    s1 = a2*np.sin(q2) + a3*np.sin(q2+q3); s2 = a2*np.cos(q2) + a3*np.cos(q2+q3); s3 = a3*np.cos(q2+q3)
    return np.array([[-np.sin(q1)*s2, -np.cos(q1)*s1, -a3*np.cos(q1)*np.sin(q2+q3)],
                     [ np.cos(q1)*s2, -np.sin(q1)*s1, -a3*np.sin(q1)*np.sin(q2+q3)],
                     [0, s2, s3]])

def Jdot(q, dq):  # verbatim (a2=a3=0.5 hard-coded in the block)
    q1, q2, q3 = q; d1, d2, d3 = dq
    S, C = np.sin, np.cos
    return np.array([
     [(d3*S(q2+q3)*S(q1))/2 - (d1*C(q1)*(C(q2+q3)+C(q2)))/2 + (d2*S(q1)*(S(q2+q3)+S(q2)))/2,
      d1*S(q1)*(S(q2+q3)/2+S(q2)/2) - (d3*C(q2+q3)*C(q1))/2 - d2*C(q1)*(C(q2+q3)/2+C(q2)/2),
      (d1*S(q2+q3)*S(q1))/2 - (d3*C(q2+q3)*C(q1))/2 - (d2*C(q2+q3)*C(q1))/2],
     [-(d3*S(q2+q3)*C(q1))/2 - (d1*S(q1)*(C(q2+q3)+C(q2)))/2 - (d2*C(q1)*(S(q2+q3)+S(q2)))/2,
      -d2*S(q1)*(C(q2+q3)/2+C(q2)/2) - (d3*C(q2+q3)*S(q1))/2 - d1*C(q1)*(S(q2+q3)/2+S(q2)/2),
      -(d1*S(q2+q3)*C(q1))/2 - (d2*C(q2+q3)*S(q1))/2 - (d3*C(q2+q3)*S(q1))/2],
     [0, -(d3*S(q2+q3))/2 - d2*(S(q2+q3)/2+S(q2)/2), -(S(q2+q3)*(d2+d3))/2]])

def Jdls(q, k=0.05):
    Jq = J(q); return Jq.T @ np.linalg.inv(Jq @ Jq.T + k*k*np.eye(3))

# ---------------- dynamics (dirDyn / M / n blocks) ----------------
# Lagrangian model, linear in p (10x1): p = p0 + mp*dp  (dirDyn: mp = 5 kg, M/n/adaptive/robust nominal: mp = 0)
P0 = np.array([245/48, 397/480, 97/480, 5/8, 733/120, 103/240, 1063/240, 2943/80, 981/80, 1.0])
DP = np.array([1/4, 1/8, 1/8, 1/4, 1/2, 1/4, 1/4, 981/200, 981/200, 0.0])
PTRUE = P0 + 5*DP; PNOM = P0.copy()

def Bm(q, p=PTRUE):
    q2, q3 = q[1], q[2]; c = np.cos
    b11 = p[0] + p[1]*c(2*q2) + p[2]*c(2*q2+2*q3) + p[3]*(c(q3) + c(2*q2+q3))
    b23 = p[5] + p[3]*c(q3)
    return np.array([[b11, 0, 0], [0, p[4] + 2*p[3]*c(q3), b23], [0, b23, p[6]]])

def Cm(q, dq, p=PTRUE):
    q2, q3 = q[1], q[2]; d1, d2, d3 = dq; s = np.sin
    A = p[1]*s(2*q2) + p[2]*s(2*q2+2*q3) + p[3]*s(2*q2+q3)
    Bq = (2*p[2]*s(2*q2+2*q3) + p[3]*(s(q3) + s(2*q2+q3)))/2
    return np.array([[-d2*A - d3*Bq, -d1*A, -d1*Bq],
                     [d1*A, -d3*p[3]*s(q3), -(d2+d3)*p[3]*s(q3)],
                     [d1*Bq, d2*p[3]*s(q3), 0]])

def gv(q, p=PTRUE):
    return np.array([0, p[7]*np.cos(q[1]) + p[8]*np.cos(q[1]+q[2]), p[8]*np.cos(q[1]+q[2])])

def nvec(q, dq, p=PTRUE): return Cm(q, dq, p) @ dq + p[9]*dq + gv(q, p)
def dirdyn(tau, q, dq): return np.linalg.solve(Bm(q), tau - nvec(q, dq))

def regressor(q, dq, dqr, ddqr):
    q2, q3 = q[1], q[2]; d1, d2, d3 = dq; r1, r2, r3 = dqr; a1, a2_, a3_ = ddqr
    c, s = np.cos, np.sin; Y = np.zeros((3, 10))
    Y[0, 0] = a1
    Y[0, 1] = a1*c(2*q2) - d1*r2*s(2*q2) - d2*r1*s(2*q2)
    Y[0, 2] = a1*c(2*q2+2*q3) - d1*r2*s(2*q2+2*q3) - d1*r3*s(2*q2+2*q3) - r1*(d2+d3)*s(2*q2+2*q3)
    Y[0, 3] = (a1*(c(q3) + c(2*q2+q3)) - d1*r2*s(2*q2+q3) - d1*r3*(s(q3) + s(2*q2+q3))/2
               - r1*(2*d2*s(2*q2+q3) + d3*(s(q3) + s(2*q2+q3)))/2)
    Y[0, 9] = r1
    Y[1, 1] = d1*r1*s(2*q2); Y[1, 2] = d1*r1*s(2*q2+2*q3)
    Y[1, 3] = 2*a2_*c(q3) + a3_*c(q3) + d1*r1*s(2*q2+q3) - d3*r2*s(q3) - r3*(d2+d3)*s(q3)
    Y[1, 4] = a2_; Y[1, 5] = a3_; Y[1, 7] = c(q2); Y[1, 8] = c(q2+q3); Y[1, 9] = r2
    Y[2, 2] = d1*r1*s(2*q2+2*q3)
    Y[2, 3] = a2_*c(q3) + d1*r1*(s(q3) + s(2*q2+q3))/2 + d2*r2*s(q3)
    Y[2, 5] = a2_; Y[2, 6] = a3_; Y[2, 8] = c(q2+q3); Y[2, 9] = r3
    return Y

N = int(round(TSIM/dt)) + 1
tt = np.arange(N)*dt
KP, KD = 50*np.eye(3), 10*np.eye(3)     # KP=diag(50), KD=diag(20)/2

# ---------------- 1) CLIK Jacobian inverse ----------------
def clik_inv():
    Kinv = 10*np.eye(3); q = q0.copy(); L = dict(q=[], qd=[], e=[], ed=[], ye=[])
    for k in range(N):
        yd, vd, _ = ref(k); ye = fk(q); e = yd - ye
        qd = np.linalg.inv(J(q)) @ (vd + Kinv @ e)
        L['q'].append(q.copy()); L['qd'].append(qd); L['e'].append(e); L['ed'].append(vd - J(q) @ qd); L['ye'].append(ye)
        q = q + dt*qd
    return {k: np.array(v) for k, v in L.items()}

# ---------------- 2) CLIK Jacobian transpose (regulation to P12, 5 s) ----------------
def clik_T():
    Kt = 100*np.eye(3); q = q0.copy(); L = dict(q=[], qd=[], e=[], ye=[])
    for k in range(N):
        yd, _, _ = ref(k); ye = fk(q); e = yd - ye; qd = J(q).T @ (Kt @ e)
        L['q'].append(q.copy()); L['qd'].append(qd); L['e'].append(e); L['ye'].append(ye)
        q = q + dt*qd
    return {k: np.array(v) for k, v in L.items()}

# ---------------- 2b) Jacobian transpose on the trajectory (extension for web comparison) ----
def clik_T_track():
    Kt = 20*np.eye(3); q = q0.copy(); L = dict(q=[], qd=[], e=[], ye=[])
    for k in range(N):
        yd, _, _ = ref(k); ye = fk(q); e = yd - ye; qd = J(q).T @ (Kt @ e)
        L['q'].append(q.copy()); L['qd'].append(qd); L['e'].append(e); L['ye'].append(ye)
        q = q + dt*qd
    return {k: np.array(v) for k, v in L.items()}

# ---------------- 3) second-order CLIK ----------------
def clik_acc(inv=lambda q: np.linalg.inv(J(q))):
    q = q0.copy(); dq = np.zeros(3); L = dict(q=[], qd=[], qdd=[], e=[], ed=[], edd=[], ye=[])
    for k in range(N):
        yd, vd, ad = ref(k); ye = fk(q); Jq = J(q); Jd = Jdot(q, dq)
        e = yd - ye; ed = vd - Jq @ dq
        qdd = inv(q) @ (ad + KD @ ed + KP @ e - Jd @ dq)
        edd = ad - (Jq @ qdd + Jd @ dq)
        for kk, v in zip(L, (q.copy(), dq.copy(), qdd, e, ed, edd, ye)): L[kk].append(v)
        q, dq = q + dt*dq, dq + dt*qdd
    return {k: np.array(v) for k, v in L.items()}

# ---------------- 4) pseudo-inverse CLIK, z relaxed, dexterity maximisation ----------------
def dGman(q):
    q2, q3 = q[1], q[2]; s, c = np.sin, np.cos
    den = 32*np.sqrt(2*c(2*q2+q3) - 4*c(4*q2+q3) + 2*c(2*q2) + c(2*q3) - c(4*q2) - 2*c(2*q2+2*q3) - 2*c(2*q2+3*q3)
                     - 7*c(4*q2+2*q3) - 6*c(4*q2+3*q3) - 2*c(4*q2+4*q3) + 10*c(q3) + 9)
    g2 = np.sqrt(2)*(16*s(4*q2+q3) - 4*s(2*q2+q3) - 4*s(2*q2) + 4*s(4*q2) + 4*s(2*q2+2*q3) + 4*s(2*q2+3*q3)
                     + 28*s(4*q2+2*q3) + 24*s(4*q2+3*q3) + 8*s(4*q2+4*q3))/den
    g3 = np.sqrt(2)*(4*s(4*q2+q3) - 2*s(2*q2+q3) - 2*s(2*q3) + 4*s(2*q2+2*q3) + 6*s(2*q2+3*q3) + 14*s(4*q2+2*q3)
                     + 18*s(4*q2+3*q3) + 8*s(4*q2+4*q3) - 10*s(q3))/den
    return np.array([0, g2, g3])

def Gman(q):
    Jx = J(q)[:2]; return np.sqrt(max(np.linalg.det(Jx @ Jx.T), 0))

def clik_pinv(alfa=100.0):
    Kp = 5*np.eye(2); q = q0.copy(); L = dict(q=[], qd=[], e=[], qN=[], self=[], w=[], ye=[], w3=[])
    for k in range(N):
        yd, vd, _ = ref(k); Jx = J(q)[:2]; Jp = Jx.T @ np.linalg.inv(Jx @ Jx.T)
        ye = fk(q); e = yd[:2] - ye[:2]
        qN = alfa*dGman(q); Pn = np.eye(3) - Jp @ Jx; sm = Pn @ qN
        qd = Jp @ (vd[:2] + Kp @ e) + sm
        for kk, v in zip(L, (q.copy(), qd, e, qN, sm, Gman(q), ye, abs(np.linalg.det(J(q))))): L[kk].append(v)
        q = q + dt*qd
    return {k: np.array(v) for k, v in L.items()}

# ---------------- dynamic controllers ----------------
def clik2_ref(dls):
    """inner second-order CLIK generating q_d, qdot_d, qddot_d (adaptive: inv; robust: DLS)"""
    return clik_acc(inv=(lambda q: Jdls(q)) if dls else (lambda q: np.linalg.inv(J(q))))

def adaptive():
    R = clik2_ref(False); Lam = 10*np.eye(3); Kd = 15*np.eye(3); Kpi = 200*np.eye(10)
    pi = PNOM.copy(); q = q0.copy(); dq = np.zeros(3)
    L = dict(q=[], qd=[], tau=[], e=[], ed=[], pi=[], ye=[])
    for k in range(N):
        qdes, dqdes, ddqdes = R['q'][k], R['qd'][k], R['qdd'][k]
        dqr = dqdes + Lam @ (qdes - q); ddqr = ddqdes + Lam @ (dqdes - dq); sig = dqr - dq
        Y = regressor(q, dq, dqr, ddqr)
        tau = np.clip(Y @ pi + Kd @ sig, -200, 200)
        for kk, v in zip(L, (q.copy(), dq.copy(), tau, qdes - q, dqdes - dq, pi.copy(), fk(q))): L[kk].append(v)
        pi = pi + dt*(Kpi @ Y.T @ sig)
        ddq = dirdyn(tau, q, dq); q, dq = q + dt*dq, dq + dt*ddq
    out = {k: np.array(v) for k, v in L.items()}; out['qdes'] = R['q']; return out

def robust():
    R = clik2_ref(True); Lam = 10*np.eye(3); Kd = 20*np.eye(3); rho, eps = 42.0, 0.1
    pi_hat = PNOM.copy(); q = q0.copy(); dq = np.zeros(3)
    L = dict(q=[], qd=[], tau=[], e=[], ed=[], u=[], ye=[])
    for k in range(N):
        qdes, dqdes, ddqdes = R['q'][k], R['qd'][k], R['qdd'][k]
        dqr = dqdes + Lam @ (qdes - q); ddqr = ddqdes + Lam @ (dqdes - dq); sig = dqr - dq
        Y = regressor(q, dq, dqr, ddqr); z = Y.T @ sig; nz = np.linalg.norm(z)
        u = (rho/nz)*z if nz > eps else (rho/eps)*z
        tau = np.clip(Y @ (pi_hat + u) + Kd @ sig, -200, 200)
        for kk, v in zip(L, (q.copy(), dq.copy(), tau, qdes - q, dqdes - dq, u, fk(q))): L[kk].append(v)
        ddq = dirdyn(tau, q, dq); q, dq = q + dt*dq, dq + dt*ddq
    out = {k: np.array(v) for k, v in L.items()}; out['qdes'] = R['q']; return out

def taskspace(ki=60.0):
    Kd, Kp, Ki = 12*np.eye(3), 50*np.eye(3), ki*np.eye(3)
    q = q0.copy(); dq = np.zeros(3); I = np.zeros(3)
    L = dict(q=[], qd=[], tau=[], e=[], ed=[], ye=[])
    for k in range(N):
        yd, vd, ad = ref(k); ye = fk(q); e = yd - ye; ed = vd - J(q) @ dq
        y = Jdls(q) @ (ad + Kd @ ed + Kp @ e + I - Jdot(q, dq) @ dq)
        tau = np.clip(Bm(q, PNOM) @ y + nvec(q, dq, PNOM), -200, 200)
        for kk, v in zip(L, (q.copy(), dq.copy(), tau, e, ed, ye)): L[kk].append(v)
        I = I + dt*(Ki @ e)
        ddq = dirdyn(tau, q, dq); q, dq = q + dt*dq, dq + dt*ddq
    return {k: np.array(v) for k, v in L.items()}

res = {}
for name, fn in [("inv", clik_inv), ("transpose", clik_T), ("acc", clik_acc),
                 ("pinv", clik_pinv), ("adaptive", adaptive), ("robust", robust), ("taskspace", taskspace), ("taskspace_noI", lambda: taskspace(0.0))]:
    res[name] = fn(); print(name, "done", flush=True)

np.savez_compressed(os.path.join(OUT, "sim.npz"),
    **{f"{n}__{k}": v for n, d in res.items() for k, v in d.items()},
    t=tt, t_tr=t_tr, s_t=s_t, ds_t=ds_t, dds_t=dds_t, Yd=Yd, Vd=Vd, Ad=Ad,
    s_z=s_z, ds_z=ds_z, dds_z=dds_z, Yz=Yz, Vz=Vz, Az=Az,
    s_geom=np.array(s_geom), kap=np.array(kap), Pg=Pg, TaskPoints=TaskPoints, virtual_pts=virtual_pts)
meta = dict(L_line=L_line, S_spline=S_spline, L_circle=L_circle, S_final=S_final, R_circle=Rc, center=cC.tolist(),
            dTheta=dTh, cont=cont, sK=sK.tolist())
json.dump(meta, open(os.path.join(OUT, "meta.json"), "w"), indent=1, default=float)
print(json.dumps(meta, indent=1, default=float))
