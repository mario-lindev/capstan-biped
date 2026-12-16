"""Regenerate the figures in docs/figures from the joint model.

Needs matplotlib and numpy (docs only; the package itself has no dependencies).
Run from the repository root:  PYTHONPATH=src python docs/make_figures.py
"""
from math import pi
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager
from matplotlib.patches import Circle, FancyArrowPatch, Rectangle

from capstan_biped.analysis import frequency_sweep, summarize
from capstan_biped.model import Joint, Transmission
from capstan_biped.sim import simulate

OUT = Path(__file__).parent / "figures"
CAD = Path(__file__).parent.parent / "cad"
INK, INK2, GRID = "#191919", "#666666", "#e4e4e4"
BLUE, ORANGE, AQUA = "#257de0", "#f47230", "#00b894"

if any("Inter" == f.name for f in font_manager.fontManager.ttflist):
    plt.rcParams["font.family"] = "Inter"
plt.rcParams.update({
    "font.size": 11, "text.color": INK, "axes.labelcolor": INK2,
    "axes.edgecolor": GRID, "xtick.color": INK2, "ytick.color": INK2,
    "axes.spines.top": False, "axes.spines.right": False,
    "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.8,
    "axes.titlesize": 13, "axes.titleweight": "bold", "axes.titlelocation": "left",
    "figure.dpi": 160, "savefig.bbox": "tight", "savefig.facecolor": "white",
})

# The proposed joint: 8:1 capstan, 10 mm drive drum, 80 mm joint drum.
PROPOSED = Transmission(drive_radius_m=0.010, joint_radius_m=0.080)
JOINT = Joint()
MOTOR_NM = PROPOSED.motor_to_joint_torque(JOINT.motor_limit_nm)
HOLD_NM = 7.5  # 7 kg robot on one bent knee, about 0.11 m moment arm


def note(fig, text):
    fig.text(0.01, -0.02, text, fontsize=9, color=INK2, ha="left", va="top")


def tracking():
    s = simulate(duration=4, frequency=1.0, amplitude=0.6, transmission=PROPOSED)
    m = summarize(s)
    t = [x.time_s for x in s]
    limit = min(PROPOSED.torque_limit_nm, MOTOR_NM)
    fig, (a, b) = plt.subplots(2, 1, figsize=(9, 5.6), sharex=True,
                               gridspec_kw={"height_ratios": [3, 2], "hspace": 0.12})
    a.plot(t, [x.target_rad for x in s], color=INK2, lw=1.5, ls=(0, (4, 3)))
    a.plot(t, [x.position_rad for x in s], color=BLUE, lw=2)
    a.set_ylabel("Joint angle (rad)")
    a.set_title("Simulated 8:1 capstan joint following a 1 Hz swing")
    a.annotate("target", (t[-1], s[-1].target_rad), xytext=(6, 8),
               textcoords="offset points", color=INK2, fontsize=10)
    a.annotate("joint", (t[-1], s[-1].position_rad), xytext=(6, -12),
               textcoords="offset points", color=INK, fontsize=10)
    b.plot(t, [x.applied_torque_nm for x in s], color=BLUE, lw=2)
    for sign in (1, -1):
        b.axhline(sign * limit, color=INK2, lw=1, ls=(0, (4, 3)))
    b.annotate(f"torque limit ±{limit:.1f} N·m", (0.05, limit), xytext=(0, -13),
               textcoords="offset points", color=INK2, fontsize=10)
    b.set_ylabel("Joint torque (N·m)")
    b.set_xlabel("Time (s)")
    b.set_ylim(-limit * 1.2, limit * 1.2)
    note(fig, f"Single-joint simulation, not hardware. RMS tracking error {m.rms_error_rad:.3f} rad, "
              f"peak torque {m.peak_torque_nm:.1f} N·m, saturated {m.saturation_fraction:.0%} of the time.")
    fig.savefig(OUT / "01-joint-tracking.png")
    plt.close(fig)


def pretension():
    t0 = np.linspace(20, 480, 400)
    bound = [Transmission(drive_radius_m=0.010, joint_radius_m=0.080, pretension_n=float(x)).torque_limit_nm
             for x in t0]
    bound = np.array(bound)
    ok = bound >= MOTOR_NM
    lo, hi = t0[ok][0], t0[ok][-1]
    fig, ax = plt.subplots(figsize=(9, 5))
    ax.axvspan(lo, hi, color=AQUA, alpha=0.12, lw=0)
    ax.plot(t0, bound, color=BLUE, lw=2)
    ax.axhline(MOTOR_NM, color=ORANGE, lw=2)
    ax.axhline(HOLD_NM, color=INK2, lw=1, ls=(0, (4, 3)))
    ax.plot([150], [PROPOSED.torque_limit_nm], "o", color=BLUE, ms=8, mec="white", mew=2)
    ax.annotate(f"model default: 150 N\n{PROPOSED.torque_limit_nm:.1f} N·m, rope slips first",
                (150, PROPOSED.torque_limit_nm), xytext=(-12, 34), textcoords="offset points",
                ha="right", fontsize=10, arrowprops={"arrowstyle": "-", "color": INK2, "lw": 0.8})
    ax.text(478, MOTOR_NM + 0.5, f"motor limit {MOTOR_NM:.1f} N·m", ha="right", fontsize=10)
    ax.text(205, HOLD_NM + 0.5, f"needed to hold one bent knee, about {HOLD_NM} N·m",
            ha="left", color=INK2, fontsize=10)
    ax.text(t0[int(np.argmax(bound))], bound.max() + 1.2, "rope bound", ha="center", fontsize=10)
    ax.text((lo + hi) / 2, 1.2, f"motor-limited window\n{lo:.0f} to {hi:.0f} N", ha="center", fontsize=10)
    ax.set_xlabel("Rope pretension (N)")
    ax.set_ylabel("Joint torque limit (N·m)")
    ax.set_ylim(0, bound.max() * 1.18)
    ax.set_xlim(20, 480)
    ax.set_title("Pretension decides whether the rope or the motor limits an 8:1 joint")
    note(fig, "From the friction and tension bound in model.py (friction 0.15, wrap 3π, 500 N span limit). "
              "Anchoring the rope ends removes the friction side of the bound.")
    fig.savefig(OUT / "02-pretension-window.png")
    plt.close(fig)
    return lo, hi


def sweep():
    freqs = [0.25, 0.5, 0.75, 1.0, 1.5, 2.0, 2.5, 3.0]
    res = frequency_sweep(freqs, duration=6, amplitude=0.35, transmission=PROPOSED)
    fig, (a, b) = plt.subplots(2, 1, figsize=(9, 5.6), sharex=True,
                               gridspec_kw={"height_ratios": [3, 2], "hspace": 0.12})
    a.plot(freqs, [m.rms_error_rad for _, m in res], color=BLUE, lw=2, marker="o", ms=8, mec="white", mew=2)
    a.set_ylabel("RMS tracking error (rad)")
    a.set_ylim(0)
    a.set_title("Tracking error grows with swing frequency (0.35 rad amplitude)")
    b.plot(freqs, [m.peak_torque_nm for _, m in res], color=BLUE, lw=2, marker="o",
           ms=8, mec="white", mew=2)
    limit = min(PROPOSED.torque_limit_nm, MOTOR_NM)
    b.axhline(limit, color=INK2, lw=1, ls=(0, (4, 3)))
    b.annotate(f"torque limit {limit:.1f} N·m", (freqs[0], limit), xytext=(0, -13),
               textcoords="offset points", color=INK2, fontsize=10)
    b.set_ylabel("Peak torque (N·m)")
    b.set_xlabel("Swing frequency (Hz)")
    b.set_ylim(0, limit * 1.15)
    note(fig, "Single-joint simulation with the default PD gains (Kp 35, Kd 4). Each run starts from rest.")
    fig.savefig(OUT / "03-frequency-sweep.png")
    plt.close(fig)


def joint_diagram():
    fig, ax = plt.subplots(figsize=(9, 5.2))
    ax.set_aspect("equal"); ax.axis("off")
    rd, rj, gap = 10, 80, 115
    ax.add_patch(Circle((0, 0), rd, fc="#dbe9fb", ec=BLUE, lw=2))
    ax.add_patch(Circle((gap, 0), rj, fc="#f4f4f4", ec=INK, lw=2))
    ax.add_patch(Circle((gap, 0), 6, fc="white", ec=INK, lw=1.5))
    ax.add_patch(Circle((0, 0), 3, fc="white", ec=BLUE, lw=1.5))
    # external tangents between the two drums
    ang = np.arcsin((rj - rd) / gap)
    for sgn in (1, -1):
        p0 = (-rd * np.sin(ang), sgn * rd * np.cos(ang))
        p1 = (gap - rj * np.sin(ang), sgn * rj * np.cos(ang))
        ax.plot([p0[0], p1[0]], [p0[1], p1[1]], color=ORANGE, lw=2.5, solid_capstyle="round")
        ax.plot(*p1, "s", color=INK, ms=7)
    # leg link
    ax.add_patch(Rectangle((gap - 9, -rj - 150), 18, 150, fc="#f4f4f4", ec=INK, lw=2))
    ax.text(gap + 16, -rj - 80, "leg link", va="center", fontsize=10)
    lab = dict(fontsize=10, va="center")
    ax.annotate("motor drum, 10 mm radius\n+ motor encoder", (-rd, 0), xytext=(-150, 0), ha="center",
                arrowprops={"arrowstyle": "-", "color": INK2, "lw": 0.8}, **lab)
    ax.annotate("joint drum, 80 mm radius\n+ joint encoder", (gap + 50, 50), xytext=(gap + 112, 96), ha="left",
                arrowprops={"arrowstyle": "-", "color": INK2, "lw": 0.8}, **lab)
    ax.annotate("2 mm Dyneema rope,\ntwo opposed spans under pretension", (50, 42), xytext=(-40, 112),
                ha="center", arrowprops={"arrowstyle": "-", "color": INK2, "lw": 0.8}, **lab)
    ax.annotate("rope ends anchored\nto the joint drum", (gap - rj * np.sin(ang), -rj * np.cos(ang)),
                xytext=(-60, -120), ha="center",
                arrowprops={"arrowstyle": "-", "color": INK2, "lw": 0.8}, **lab)
    ax.text(gap, 0 + 22, "8 : 1", ha="center", fontsize=15, fontweight="bold")
    ax.set_xlim(-250, gap + 270); ax.set_ylim(-rj - 160, 140)
    ax.set_title("One CAPSTAN joint: rope replaces gears", loc="left")
    note(fig, "Concept drawing, not to final detail. Encoders on both drums measure rope stretch as the difference between them.")
    fig.savefig(OUT / "04-capstan-joint-concept.png")
    plt.close(fig)


def robot_layout():
    fig, ax = plt.subplots(figsize=(7.5, 8))
    ax.set_aspect("equal"); ax.axis("off")
    hip = np.array([0.0, 430.0])
    def leg(qh, qk, color, z):
        knee = hip + 220 * np.array([np.sin(qh), -np.cos(qh)])
        ank = knee + 220 * np.array([np.sin(qh + qk), -np.cos(qh + qk)])
        ax.plot(*zip(hip, knee, ank), color=color, lw=9, solid_capstyle="round", zorder=z)
        ax.plot([ank[0] - 35, ank[0] + 75], [ank[1] - 14, ank[1] - 14], color=color, lw=9,
                solid_capstyle="round", zorder=z)
        for p, r in ((knee, 30), (ank, 22)):
            ax.add_patch(Circle(p, r, fc="white", ec=color, lw=2, zorder=z + 1))
        return knee, ank
    leg(np.radians(-18), np.radians(30), "#b9b9b9", 1)
    knee, ank = leg(np.radians(20), np.radians(-35), INK, 3)
    ax.add_patch(Rectangle((-70, 430), 140, 170, fc="#f4f4f4", ec=INK, lw=2, zorder=2))
    ax.add_patch(Circle(hip, 34, fc="white", ec=INK, lw=2, zorder=5))
    for dx in (-36, 36):
        ax.add_patch(Circle((dx, 520), 22, fc="#dbe9fb", ec=BLUE, lw=2, zorder=4))
    ax.add_patch(Circle((0, 566), 14, fc="#dbe9fb", ec=BLUE, lw=2, zorder=4))
    ground = min(ank[1], 0) - 24
    ax.plot([-260, 330], [ground, ground], color=INK2, lw=1)
    ax.plot([-70, -250], [560, 560], color=INK2, lw=2, ls=(0, (4, 3)))
    lab = dict(fontsize=10, va="center")
    arrow = {"arrowstyle": "-", "color": INK2, "lw": 0.8}
    ax.annotate("motors and controllers\nkept high, near the torso", (36, 520), xytext=(150, 560), arrowprops=arrow, **lab)
    ax.annotate("hip pitch", hip, xytext=(150, 440), arrowprops=arrow, **lab)
    ax.annotate("knee", knee, xytext=(knee[0] + 110, knee[1] + 10), arrowprops=arrow, **lab)
    ax.annotate("ankle pitch", ank, xytext=(ank[0] + 105, ank[1] + 40), arrowprops=arrow, **lab)
    ax.annotate("boom: stops sideways\nfalls during early tests", (-250, 560), xytext=(-250, 640), ha="center",
                arrowprops=arrow, **lab)
    ax.text(-330, 300, "thigh 220 mm\nshank 220 mm\n6 joints, 8:1 each\ntarget mass under 7 kg",
            fontsize=10, va="center", color=INK2)
    ax.text(ank[0] + 20, ground - 18, "soft TPU sole", fontsize=10, color=INK2, va="top", ha="center")
    ax.set_xlim(-350, 380); ax.set_ylim(ground - 45, 690)
    ax.set_title("CAPSTAN layout, side view", loc="left")
    note(fig, "Concept drawing of the planned robot. No hardware has been built yet.")
    fig.savefig(OUT / "05-robot-layout-concept.png")
    plt.close(fig)


def drum(radius, length, bore, cx, groove=0.9, pitch=2.6, flange=2.5, nt=144):
    """Watertight drum with a helical rope groove. Returns (vertices, faces)."""
    nz = max(int(length / 0.33), 8)
    th = np.linspace(0, 2 * pi, nt, endpoint=False)
    z = np.linspace(0, length, nz)
    T, Z = np.meshgrid(th, z)
    phase = (Z - pitch * T / (2 * pi)) / pitch
    cut = groove * 0.5 * (1 + np.cos(2 * pi * phase))
    cut = np.where((Z < flange) | (Z > length - flange), -1.5, cut)  # raised flanges
    R = radius - cut
    outer = np.stack([cx + R * np.cos(T), R * np.sin(T), Z], -1).reshape(-1, 3)
    inner = np.array([[cx + bore * np.cos(a), bore * np.sin(a), zz] for zz in (0, length) for a in th])
    verts = np.vstack([outer, inner])
    f = []
    for i in range(nz - 1):
        for j in range(nt):
            a, b = i * nt + j, i * nt + (j + 1) % nt
            c, d = a + nt, b + nt
            f += [(a, b, d), (a, d, c)]
    o0, o1, i0, i1 = 0, (nz - 1) * nt, nz * nt, nz * nt + nt
    for j in range(nt):
        k = (j + 1) % nt
        f += [(o0 + j, i0 + k, o0 + k), (o0 + j, i0 + j, i0 + k)]          # bottom cap
        f += [(o1 + j, o1 + k, i1 + k), (o1 + j, i1 + k, i1 + j)]          # top cap
        f += [(i0 + j, i1 + j, i1 + k), (i0 + j, i1 + k, i0 + k)]          # bore
    return verts, np.array(f)


def stl_and_render():
    CAD.mkdir(exist_ok=True)
    parts = [drum(10, 32, 4, 0), drum(80, 32, 6, 96)]
    import struct
    with open(CAD / "capstan-8to1-drums-concept.stl", "wb") as fh:
        fh.write(b"capstan 8:1 drum pair, concept model, mm".ljust(80))
        fh.write(struct.pack("<I", sum(len(f) for _, f in parts)))
        for v, f in parts:
            tri = v[f].astype("<f4")
            n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
            n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
            rec = np.zeros(len(tri), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
            rec["n"], rec["v"] = n, tri
            fh.write(rec.tobytes())
    from matplotlib.colors import LightSource
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    fig = plt.figure(figsize=(9, 5.6))
    ax = fig.add_subplot(projection="3d")
    ls = LightSource(azdeg=300, altdeg=50)
    for (v, f), base in zip(parts, ("#9cc3f3", "#d9d9d9")):
        tri = v[f[::1]]
        n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
        shade = 0.35 + 0.65 * np.clip(n @ ls.direction, 0, 1)
        rgb = np.array(matplotlib.colors.to_rgb(base))
        cols = shade[:, None] * rgb[None, :]
        pc = Poly3DCollection(tri, facecolors=cols, edgecolors=cols, linewidths=0.3)
        ax.add_collection3d(pc)
    ax.set_xlim(-15, 180); ax.set_ylim(-97.5, 97.5); ax.set_zlim(-81.5, 113.5)
    ax.set_box_aspect((1, 1, 1), zoom=1.45); ax.view_init(elev=28, azim=-62); ax.set_axis_off()
    fig.suptitle("8:1 drum pair with helical rope grooves (concept model)", x=0.02, ha="left",
                 fontsize=13, fontweight="bold")
    note(fig, "Render of cad/capstan-8to1-drums-concept.stl. Drive drum 10 mm radius, joint drum 80 mm radius, "
              "2 mm rope groove. Not yet a print-ready part.")
    fig.savefig(OUT / "06-drum-pair-render.png")
    plt.close(fig)


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    tracking()
    lo, hi = pretension()
    sweep()
    joint_diagram()
    robot_layout()
    stl_and_render()
    print(f"ratio {PROPOSED.ratio:.1f}  motor-limited {MOTOR_NM:.2f} N·m  "
          f"rope bound at 150 N {PROPOSED.torque_limit_nm:.2f} N·m  window {lo:.0f}-{hi:.0f} N")
