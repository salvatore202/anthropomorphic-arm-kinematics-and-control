import numpy as np, json
import sys
DD=sys.argv[1] if len(sys.argv)>1 else 'data'; OUTF=sys.argv[2] if len(sys.argv)>2 else 'docs/data.json'
d=np.load(DD+'/sim.npz'); M=json.load(open(DD+'/metrics.json'))
t=d['t']; Yd=d['Yd']; step=20
R=lambda a,n=4: np.round(np.asarray(a,float),n).tolist()
def yd(n): k=np.minimum(np.arange(n),len(Yd)-1); return Yd[k]
info={
 'inv':('CLIK · J⁻¹','kin','q̇ = J⁻¹(q)(ẏd + K e),  K = 10 I'),
 'transpose':('CLIK · Jᵀ','kin','q̇ = Jᵀ(q) Kt e,  Kt = 100 I  (tracking, no feed-forward)'),
 'acc':('CLIK · 2nd order','kin','q̈ = J⁻¹(ÿd + KD ė + KP e − J̇q̇),  KP = 50 I, KD = 10 I'),
 'pinv':('CLIK · J† (xy)','kin','q̇ = J†(ẏd + K e) + (I − J†J) α∇G,  K = 5 I, α = 100'),
 'adaptive':('Adaptive','dyn','τ = Yπ̂ + KD σ,  π̂̇ = Kπ Yᵀσ,  π̂(0) = π₀ (no payload),  Λ = 10 I, KD = 15 I, Kπ = 200 I₁₀'),
 'robust':('Robust','dyn','τ = Y(π₀ + u) + KD σ,  ρ̄ = 42, ε = 0.1, KD = 20 I'),
 'taskspace':('Task-space ID + I','dyn','τ = B̂ y + n̂ (model without payload),  y = J⁻¹(ÿd + KD ė + KP e + KI∫e − J̇q̇),  KP 50, KD 12, KI 60'),
 'taskspace_noI':('Task-space ID, KI = 0','dyn','Same controller without integral action: the 5 kg payload leaves a steady-state error'),
}
out={'dt':step*1e-3,'T':20,'traj':R(d['Pg'][::10]),'way':R(d['TaskPoints'].T),'P12':[0.2,0.24,0.3],'ctrl':{}}
out['yd']=R(yd(len(t))[::step])
for n,(lab,kind,law) in info.items():
    q=d[n+'__q'][::step]; ye=d[n+'__ye']; 
    if n=='pinv': e=yd(len(ye))-ye; e[:,2]=0
    else: e=yd(len(ye))-ye
    e=e[::step]
    c={'label':lab,'kind':kind,'law':law,'q':R(q),'qd':R(d[n+'__qd'][::step],3),'e':R(e,5),'m':M[n]}
    if n+'__tau' in d.files: c['tau']=R(d[n+'__tau'][::step],2)
    if n=='pinv': c['w']=R(d['pinv__w'][::step])
    out['ctrl'][n]=c
import math
fix=lambda o: {k:fix(v) for k,v in o.items()} if isinstance(o,dict) else [fix(v) for v in o] if isinstance(o,list) else (None if isinstance(o,float) and math.isnan(o) else o)
out=fix(out); s=json.dumps(out,separators=(',',':'),ensure_ascii=False,allow_nan=False); open(OUTF,'w').write(s); print(len(s)/1e3,'KB')
