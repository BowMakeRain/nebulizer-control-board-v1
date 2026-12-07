#!/usr/bin/env python3
"""PCB thermal profile figure from a pseudo-colour thermal screenshot (NOT radiometric: no temperature data in the file).
Temperatures are reconstructed from the palette position and anchored to 3 known points: PCB bulk = ambient (SHT45), motor driver and buck converter (labels from the viewer)."""
import sys, colorsys
import numpy as np
from PIL import Image
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
SRC = sys.argv[1] if len(sys.argv) > 1 else "analysis/thermal_pcb_source.jpg"
OUT = sys.argv[2] if len(sys.argv) > 2 else "analysis/plots/pcb_thermal_profile.png"
AMB, T_MOTOR, T_BUCK = 33.7, 53.20, 70.37
im = np.array(Image.open(SRC).convert("RGB"))
X0, X1, Y0, Y1 = 490, 826, 191, 716                       # inside the white ROI rectangle = the PCB
crop = im[Y0:Y1, X0:X1].copy(); H, W = crop.shape[:2]
# viewer overlays (text labels, markers) -> masked
MASKS = [(690, 247, 783, 280), (528, 551, 608, 583), (685, 278, 695, 290), (565, 582, 576, 592), (805, 693, 822, 710)]
mask = np.zeros((H, W), bool)
for x0, y0, x1, y1 in MASKS: mask[max(0, y0 - Y0 - 2):max(0, y1 - Y0 + 2), max(0, x0 - X0 - 2):max(0, x1 - X0 + 2)] = True
label_mask = mask.copy()

def pos(rgb):                                              # palette position: green -> blue -> purple -> orange -> yellow -> pink/white
    r, g, b = rgb / 255.0; h, s, v = colorsys.rgb_to_hsv(r, g, b)
    if v > 0.8 and s < 0.6: return 1.2 + (0.6 - s) * 0.5
    return h + 1.0 if h < 0.25 else h
V = crop.max(axis=2) / 255.0
dark = V < 0.30; mask |= dark                                           # mounting holes / dark cables: no usable colour
P = np.array([[pos(crop[y, x]) for x in range(W)] for y in range(H)])
def p_at(x, y): return float(np.median([pos(im[yy, xx]) for yy in range(y - 2, y + 3) for xx in range(x - 2, x + 3)]))
p_bulk = float(np.median(P[~mask & (P > 0.6) & (P < 0.85)])); p_motor = p_at(570, 587); p_buck = 1.2 + (0.6 - 0.29) * 0.5   # buck pixel is under the marker: use its pink-white
xs = [p_bulk, p_motor, p_buck]; ys = [AMB, T_MOTOR, T_BUCK]
T = np.interp(P, xs, ys); lo = (P < xs[0]); T[lo] = AMB + (P[lo] - xs[0]) * (ys[1] - ys[0]) / (xs[1] - xs[0]); hi = P > xs[2]; T[hi] = T_BUCK + (P[hi] - xs[2]) * (ys[2] - ys[1]) / (xs[2] - xs[1])
def med3(A):
    pad = np.pad(A, 1, mode="edge"); st = np.stack([pad[dy:dy + A.shape[0], dx:dx + A.shape[1]] for dy in range(3) for dx in range(3)]); return np.median(st, 0)
T = med3(med3(T))                                          # suppress JPEG chroma edge artefacts
T[mask] = np.nan
Td = T.copy()                                              # display copy: fill masked areas along rows
for x in range(W):                                         # fill label boxes along the column (they sit in flat areas)
    m = label_mask[:, x] & ~dark[:, x]; ok = ~mask[:, x]
    if m.any() and ok.any(): idy = np.arange(H); Td[m, x] = np.interp(idy[m], idy[ok], T[ok, x])
Td[dark] = np.nan
col_max, col_mean, col_min = np.nanmax(T, 0), np.nanmean(T, 0), np.nanmin(T, 0)
row_max, row_mean, row_min = np.nanmax(T, 1), np.nanmean(T, 1), np.nanmin(T, 1)
hy, hx = np.unravel_index(np.nanargmax(T), T.shape)
fig = plt.figure(figsize=(11, 13), facecolor="#101010"); gs = fig.add_gridspec(2, 3, width_ratios=[W, 150, 20], height_ratios=[150, H], hspace=0.04, wspace=0.04, left=0.06, right=0.94, top=0.93, bottom=0.075)
axc, axi, axr, axb = fig.add_subplot(gs[0, 0]), fig.add_subplot(gs[1, 0]), fig.add_subplot(gs[1, 1]), fig.add_subplot(gs[1, 2])
for ax in (axc, axi, axr): ax.set_facecolor("#181818"); ax.tick_params(colors="#bbb", labelsize=8); [s.set_color("#444") for s in ax.spines.values()]
vmin, vmax = np.floor(np.nanpercentile(T, 1)), np.ceil(np.nanmax(T))
cm = plt.get_cmap("turbo").copy(); cm.set_bad("#303030")
imh = axi.imshow(np.ma.masked_invalid(Td), cmap=cm, vmin=vmin, vmax=vmax, aspect="equal", extent=(0, W, H, 0)); axi.set_xlabel("column (px)    [dark gray = dark objects / mounting holes: no data]", color="#bbb"); axi.set_ylabel("row (px)", color="#bbb")
axi.add_patch(plt.Circle((hx, hy), 9, fill=False, ec="white", lw=2)); axi.text(hx - 12, hy - 14, f"hottest ~{T[hy, hx]:.0f} C", color="white", fontsize=10, va="bottom", ha="right", fontweight="bold")
for nm, (px, py, t) in {"motor driver": (570, 587, T_MOTOR), "buck converter": (690, 287, T_BUCK)}.items():
    axi.plot(px - X0, py - Y0, "+", color="white", ms=9); axi.text(px - X0 + 8, py - Y0 + 18, f"{nm} {t:.1f} C (label)", color="white", fontsize=8)
axc.plot(col_max, color="#ff4d4d", lw=1.4, label="max"); axc.plot(col_mean, color="white", lw=1.6, label="mean"); axc.plot(col_min, color="#4da6ff", lw=1.4, label="min")
axc.set_xlim(0, W); axc.set_ylabel("C", color="#bbb"); axc.set_title("temperature along each column (vertical lines of pixels) - top view of the PCB", color="#ddd", fontsize=9, loc="left"); axc.legend(loc="upper left", fontsize=8, facecolor="#222", labelcolor="white", ncol=3); axc.tick_params(labelbottom=False)
axr.plot(row_max, np.arange(H), color="#ff4d4d", lw=1.4); axr.plot(row_mean, np.arange(H), color="white", lw=1.6); axr.plot(row_min, np.arange(H), color="#4da6ff", lw=1.4)
axr.set_ylim(H, 0); axr.tick_params(labelleft=False); axr.set_xlabel("C along each row", color="#bbb"); axr.set_xlim(vmin, vmax)
cb = fig.colorbar(imh, cax=axb); cb.ax.tick_params(colors="#bbb", labelsize=8); cb.set_label("estimated C", color="#bbb")
fig.suptitle("Nebulizer PCB V1 - estimated temperature profile (cropped to the PCB)", color="white", fontsize=13, fontweight="bold", y=0.975)
fig.text(0.5, 0.008, f"ESTIMATED from the pseudo-colour screenshot (no radiometric data in the file). Anchors: PCB bulk = ambient {AMB} C (SHT45), motor driver {T_MOTOR} C, buck converter {T_BUCK} C (viewer labels). Viewer labels masked. Accuracy a few C; peaks are less certain.", color="#e8c070", fontsize=7.5, ha="center", wrap=True)
fig.savefig(OUT, dpi=110, facecolor=fig.get_facecolor())
print("anchors p:", [round(v, 3) for v in xs], "T range %.1f..%.1f, hottest %.1f at (%d,%d)" % (np.nanmin(T), np.nanmax(T), T[hy, hx], hx + X0, hy + Y0), "col max range %.1f-%.1f" % (col_max.min(), col_max.max()))
