#!/usr/bin/env python3
"""FLIR ResearchIR .seq + nebulizer CSV log -> time-synced figure and video.
Frame parsing follows IPS_Benchtop/post_processing/scripts/seqlib.py. Sync: both clocks are absolute UTC epoch (camera frame timestamp vs bridge host_epoch_s).
usage: thermal_sync.py REC.seq LOG.csv OUT_PREFIX [--no-video] [--title "pulse description"]"""
import sys, re, struct
import numpy as np, pandas as pd
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
SEQ, LOG, OUT = sys.argv[1:4]; VIDEO = "--no-video" not in sys.argv
TITLE = sys.argv[sys.argv.index("--title") + 1] if "--title" in sys.argv else "heater pulse"
def load(path):
    d = open(path, "rb").read(); frames, times, cal = [], [], None
    for o in [m.start() for m in re.finditer(b"FFF\x00", d)]:
        io, n = struct.unpack_from("<II", d, o + 24)
        if not (0 < n < 64 and 0 < io < 4096 and o + io + n * 32 <= len(d)): continue
        tags = {}
        for i in range(n):
            t, sub, ver, ix, ptr, size = struct.unpack_from("<HHIIII", d, o + io + i * 32)[:6]; tags[t] = (ptr, size)
        if 1 not in tags or 32 not in tags: continue
        w, h = struct.unpack_from("<HH", d, o + tags[1][0] + 2)
        frames.append(np.frombuffer(d, dtype="<u2", count=w * h, offset=o + tags[1][0] + 32).reshape(h, w))
        cp = o + tags[32][0]; sec, ms = struct.unpack_from("<II", d, cp + 0x384); times.append(sec + ms / 1000)
        R1, B, F = struct.unpack_from("<fff", d, cp + 0x58); Oo, R2 = struct.unpack_from("<if", d, cp + 0x308); cal = (R1, B, F, Oo, R2)
    return np.stack(frames), np.array(times), cal
fr, tabs, (R1, B, F, O, R2) = load(SEQ)
T = (B / np.log(R1 / (R2 * (fr.astype(np.float32) + O)) + F) - 273.15).astype(np.float32); t0 = tabs[0]; tc = tabs - t0
d = pd.read_csv(LOG); tl = d.host_epoch_s.values - t0                      # log time on the camera clock
CH = [("REG", "reg", "U9", "tab:red"), ("NOZZLE", "nozzle", "U12", "tab:blue"), ("AIR TANK", "extra1", "U15", "tab:green"), ("AIR HEATER 1", "extra3", "U13", "tab:purple"), ("AIR HEATER 2", "extra4", "U16", "tab:orange")]
DT = {n: d[f"{u}.Die temp (C)"].values for n, k, u, c in CH}
ALLU = ["U9", "U12", "U15", "U10", "U13", "U16"]
P = {n: d[f"{u}.Power (W)"].values for n, k, u, c in CH}; Itot = sum(d[f"{u}.Current (mA)"].values for u in ALLU) / 1000.0; Ptot = sum(d[f"{u}.Power (W)"].fillna(0).values for u in ALLU)
# points from the labelled image (960x720 viewer image = 3x the 320x240 sensor): buck converter, motor driver; snap to the local hottest pixel in frame 0
# points outlined by the user on a 4.8x enlarged frame (black scribbles): e-fuse, air heater 1, air heater 2 -> sensor pixels via two fiducials (buck 230,97 / motor 191,195)
PTS = {"E-fuse": (199, 94), "Air Heater 1": (220, 175), "Air Heater 2": (255, 177)}
def snap(x, y, r=3):
    w = T[0, y - r:y + r + 1, x - r:x + r + 1]; dy, dx = np.unravel_index(np.argmax(w), w.shape); return x - r + dx, y - r + dy
PTS = {k: (v if k.startswith("Air") else snap(*v)) for k, v in PTS.items()}   # air heaters: fixed on the peak-frame hot-spot centroids
def trace(x, y): return T[:, y - 1:y + 2, x - 1:x + 2].mean((1, 2))
TR = {k: trace(*v) for k, v in PTS.items()}
pcb = T[:, 70:210, 165:275]; TR["PCB mean"] = pcb.mean((1, 2))
on = np.any([d[f"{k}.mode"].values > 0 for _, k, _, _ in CH], 0); ton, toff = tl[on].min(), tl[on].max() + 0.1
print("pulse on (camera clock): %.2f .. %.2f s" % (ton, toff), "| frames", len(T), "span %.1fs" % tc[-1])
for k, v in TR.items(): print(f"{k}: start {v[:30].mean():.1f} C, peak {v.max():.1f} C at {tc[np.argmax(v)]:.1f}s, rise {v.max() - v[:30].mean():.2f} C")
print("peak total current %.2f A, peak total power %.0f W" % (np.nanmax(Itot), np.nanmax(Ptot)))
WIN = 2.0; tlo, thi = max(0, ton - WIN), min(tc[-1], toff + WIN)           # show only the pulse +-2 s
vmin, vmax = 22, float(np.percentile(T[:, 60:215, 160:280], 99.9))
COL = {"E-fuse": "#e7298a", "Air Heater 1": "#00a6a6", "Air Heater 2": "#8c564b", "PCB mean": "#555555"}
def draw(cur=None, fig=None):
    fig = fig or plt.figure(figsize=(14, 10)); fig.clear()
    gs = fig.add_gridspec(4, 2, width_ratios=[1, 1.5], height_ratios=[1, 1.0, 0.7, 0.9], hspace=0.28, wspace=0.14, left=0.05, right=0.98, top=0.92, bottom=0.07)
    axi = fig.add_subplot(gs[:, 0]); i = int(np.argmin(abs(tc - (cur if cur is not None else tc[-1]))))
    axi.imshow(T[i, 55:225, 150:290], cmap="inferno", vmin=vmin, vmax=vmax, extent=(150, 290, 225, 55)); axi.set_title(f"thermal  t = {tc[i]:.2f} s" + ("   (heaters ON)" if ton <= tc[i] <= toff else ""), fontsize=11)
    for k, (x, y) in PTS.items(): axi.plot(x, y, "o", mfc="none", mec=COL[k], ms=14, mew=2); axi.text(x + 6, y - 5, f"{k}\n{TR[k][i]:.1f} C", color="white", fontsize=9, fontweight="bold", va="center")
    axi.set_xticks([]); axi.set_yticks([])
    a1, a2, a3, a4 = (fig.add_subplot(gs[r, 1]) for r in range(4))
    for k in ("E-fuse", "Air Heater 1", "Air Heater 2", "PCB mean"): a1.plot(tc, TR[k], color=COL[k], lw=2 if k != "PCB mean" else 1.4, ls="-" if k != "PCB mean" else "--", label=k)
    a1.set_ylabel("temperature (C)"); a1.set_ylim(np.floor(min(v[(tc >= tlo) & (tc <= thi)].min() for v in TR.values()) - 1), np.ceil(max(v[(tc >= tlo) & (tc <= thi)].max() for v in TR.values()) + 4)); a1.legend(loc="upper left", fontsize=8, ncol=4); a1.set_title("Temperature at the outlined points on the PCB (3x3 pixel mean) and PCB mean", fontsize=10, loc="left")
    for n, k, u, c in CH: a2.plot(tl, P[n], color=c, lw=1.8, ls="--" if n in ("REG", "AIR HEATER 1") else "-", label=n)
    a2.plot(tl, Ptot, color="black", lw=2.2, label="total (6 INA740)"); a2.set_ylabel("power (W)"); a2.legend(loc="center left", fontsize=8, ncol=1); a2.set_title("Heater channel power (each channel's INA740, 10 Hz)", fontsize=10, loc="left")
    for n, k, u, c in CH: a4.plot(tl, DT[n], color=c, lw=1.8, ls="--" if n in ("REG", "AIR HEATER 1") else "-", label=f"{n} ({u})")
    a4.set_ylabel("INA740 die temp (C)"); a4.set_xlabel("time on the camera clock (s)"); a4.legend(loc="upper left", fontsize=7, ncol=3); a4.set_title("Die temperature of each heater channel's INA740", fontsize=10, loc="left")
    a3.plot(tl, Itot, color="black", lw=2); a3.set_ylabel("total current (A)"); a3.set_title("Total current drawn by the six heater channels (sum of the INA740s)", fontsize=10, loc="left")
    ip, pp = int(np.nanargmax(Itot)), int(np.nanargmax(Ptot))
    a2.annotate(f"peak total power {Ptot[pp]:.0f} W", (tl[pp], Ptot[pp]), xytext=(tl[pp] + 0.45, Ptot[pp] * 0.93), fontsize=10, fontweight="bold", arrowprops=dict(arrowstyle="->"), bbox=dict(boxstyle="round", fc="white", ec="black"))
    a3.annotate(f"peak total current {Itot[ip]:.1f} A", (tl[ip], Itot[ip]), xytext=(tl[ip] + 0.45, Itot[ip] * 0.8), fontsize=10, fontweight="bold", arrowprops=dict(arrowstyle="->"), bbox=dict(boxstyle="round", fc="white", ec="black"))
    a2.set_ylim(-20, Ptot.max() * 1.12); a3.set_ylim(-1, Itot.max() * 1.15)
    w = (tl >= tlo) & (tl <= thi); dv = np.concatenate([v[w] for v in DT.values()]); a4.set_ylim(np.nanmin(dv) - 1, np.nanmax(dv) + 2)
    for a in (a1, a2, a3, a4):
        a.axvspan(ton, toff, color="orange", alpha=.15); a.grid(alpha=.3); a.set_xlim(tlo, thi)
        if cur is not None: a.axvline(cur, color="k", lw=1.2)
        if a is not a4: a.tick_params(labelbottom=False)
    fig.suptitle("Nebulizer PCB V1 - " + TITLE + ": thermal video synced with PDB-fed power\n(" + SEQ.split("/")[-1] + " + " + LOG.split("/")[-1] + ")", fontsize=12, fontweight="bold")
    return fig
fig = draw(ton + 0.5); fig.savefig(OUT + ".png", dpi=100); print("wrote", OUT + ".png")
if VIDEO:
    import imageio_ffmpeg, subprocess
    step = 2; idx = [i for i in range(0, len(T), step) if tlo <= tc[i] <= thi]; fig = plt.figure(figsize=(14, 10)); fig.set_dpi(80)
    p = subprocess.Popen([imageio_ffmpeg.get_ffmpeg_exe(), "-y", "-f", "rawvideo", "-pix_fmt", "rgba", "-s", "1120x800", "-r", "15", "-i", "-", "-vcodec", "libx264", "-pix_fmt", "yuv420p", "-crf", "20", OUT + ".mp4"], stdin=subprocess.PIPE, stderr=subprocess.DEVNULL)
    for i in idx: draw(tc[i], fig); fig.canvas.draw(); p.stdin.write(np.asarray(fig.canvas.buffer_rgba()).tobytes())
    p.stdin.close(); p.wait(); print("wrote", OUT + ".mp4")
