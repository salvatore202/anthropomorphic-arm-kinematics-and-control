"""
Render docs/media/controllers_comparison.gif: the arm executing the
adaptive, robust and task-space inverse dynamics controllers side by side.

Usage:  python tools/make_comparison_gif.py docs/data.json docs/media/controllers_comparison.gif
(docs/data.json is the same file consumed by the web app)
"""
import sys, json, io
import numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from PIL import Image

src, dst = sys.argv[1], sys.argv[2]
D = json.load(open(src))
KEYS = [("adaptive", "#f97316"), ("robust", "#22c55e"), ("taskspace", "#e8251a")]
a2 = a3 = 0.5

def pts(q):
    q1, q2, q3 = q
    c1, s1 = np.cos(q1), np.sin(q1)
    r = a2*np.cos(q2) + a3*np.cos(q2+q3)
    return np.array([[0, 0, 0], [a2*c1*np.cos(q2), a2*s1*np.cos(q2), a2*np.sin(q2)],
                     [c1*r, s1*r, a2*np.sin(q2) + a3*np.sin(q2+q3)]])

traj = np.array(D["traj"]); dt = D["dt"]
frames = []
for k in range(0, len(D["ctrl"]["adaptive"]["q"]), 8):          # 0.16 s per frame
    fig = plt.figure(figsize=(10.5, 3.8), dpi=80, facecolor="#0e1114")
    for i, (key, col) in enumerate(KEYS):
        c = D["ctrl"][key]; ax = fig.add_subplot(1, 3, i+1, projection="3d", facecolor="#0e1114")
        ax.plot(*traj.T, color="#d5dbe0", lw=1)
        ee = np.array([pts(q)[-1] for q in c["q"][:k+1]])
        ax.plot(*ee.T, color=col, lw=1.2)
        ax.plot([0, 0], [0, 0], [-0.6, -0.03], color="#5c656d", lw=6)
        P = pts(c["q"][k]); ax.plot(*P.T, "-o", color="white", lw=5, ms=6); ax.plot(*P.T, color=col, lw=3)
        e = np.linalg.norm(c["e"][k])
        ax.set_title(f"{c['label']}\n‖e‖ = {e:.3f} m", color="white", fontsize=10)
        ax.set_xlim(-0.6, 0.8); ax.set_ylim(-0.7, 0.7); ax.set_zlim(-0.6, 0.6)
        ax.view_init(22, -50); ax.set_axis_off(); ax.set_box_aspect((1.4, 1.4, 1.2), zoom=1.55)
    fig.subplots_adjust(0, 0, 1, 0.9, 0, 0); fig.text(0.5, 0.03, f"t = {k*dt:5.2f} s", color="white", ha="center")
    buf = io.BytesIO(); fig.savefig(buf, format="png", facecolor=fig.get_facecolor()); plt.close(fig)
    frames.append(Image.open(buf).convert("P", palette=Image.ADAPTIVE))
frames[0].save(dst, save_all=True, append_images=frames[1:], duration=80, loop=0, optimize=False)
print("saved", dst, len(frames), "frames")
