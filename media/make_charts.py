"""Charts for media/, drawn from the simulation. Run: python media/make_charts.py"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from capstan_biped import design as d, gait
from capstan_biped.model import Transmission

OUT = Path(__file__).parent
INK, INK2, GRID = "#191919", "#666666", "#e4e4e4"
BLUE, ORANGE, AQUA, REST = "#257de0", "#f47230", "#00b894", "#b9bcc2"
plt.rcParams.update({
    "font.family": ["Helvetica Neue", "Arial", "DejaVu Sans"], "font.size": 13, "text.color": INK,
    "axes.labelcolor": INK2, "axes.edgecolor": GRID, "xtick.color": INK2, "ytick.color": INK2,
    "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True, "grid.color": GRID,
    "grid.linewidth": 0.8, "axes.axisbelow": True, "figure.dpi": 200, "savefig.facecolor": "white",
})


def finish(fig, name, title, note):
    fig.text(0.04, 0.955, title, fontsize=18, fontweight="bold", va="top")
    fig.text(0.04, 0.025, note, fontsize=10.5, color=INK2, va="bottom")
    fig.savefig(OUT / name)
    plt.close(fig)
    print(name)


def torque_limits(walk, hop):
    free, fixed = Transmission(anchored=False), d.DRIVE
    rows = [("Rope slips, free ends", free.friction_limit_nm, REST), ("Motor limit, 30 A", fixed.motor_to_joint_torque(2.5), REST),
            ("Span goes slack, anchored ends", fixed.taut_limit_nm, REST),
            ("Walking at 0.2 m/s, peak", walk, BLUE), ("Landing a 23 mm hop, peak", hop, BLUE)]
    fig, ax = plt.subplots(figsize=(10, 5.6))
    fig.subplots_adjust(left=0.31, right=0.94, top=0.80, bottom=0.17)
    y = [5.4, 4.4, 3.4, 1.8, 0.8]
    ax.barh(y, [r[1] for r in rows], height=0.56, color=[r[2] for r in rows])
    for yy, (_, v, _) in zip(y, rows):
        ax.text(v + 0.4, yy, f"{v:.1f}", va="center", fontweight="bold")
    ax.set_yticks(y, [r[0] for r in rows], color=INK)
    ax.tick_params(length=0)
    ax.grid(axis="y", visible=False)
    ax.set_xlim(0, 28); ax.set_xlabel("Knee torque (N·m)")
    ax.text(0, 5.95, "Limits at 150 N pretension", color=INK2, fontsize=11)
    ax.text(0, 2.35, "Simulated loads", color=INK2, fontsize=11)
    finish(fig, "07_torque_limits.png", "Anchoring the rope moves the limit from friction to the motor",
           "Simulation. Landing exceeds the motor limit because the impact drives the joint, not the motor; both spans still stay taut.")


def walking_loads(log):
    t, torque = log.column("t"), log.column("torque")
    keep = t > 0.2
    limit = d.DRIVE.motor_to_joint_torque(2.5)
    fig, axes = plt.subplots(3, 1, figsize=(10, 7), sharex=True)
    fig.subplots_adjust(left=0.10, right=0.96, top=0.86, bottom=0.14, hspace=0.18)
    for i, (ax, name) in enumerate(zip(axes, ("Hip", "Knee", "Ankle"))):
        ax.plot(t[keep], torque[keep, i], color=BLUE, lw=1.5)
        for s in (1, -1):
            ax.axhline(s * limit, color=INK2, lw=1, ls=(0, (4, 3)))
        ax.set_ylim(-20, 20); ax.set_yticks([-15, 0, 15])
        ax.text(0.008, 0.80, name, transform=ax.transAxes, fontweight="bold")
    axes[0].text(t[-1], limit - 1.2, f"motor limit ±{limit:.0f} N·m", ha="right", va="top", color=INK2, fontsize=10.5)
    axes[1].set_ylabel("Joint torque, right leg (N·m)")
    axes[2].set_xlabel("Time (s)"); axes[2].set_xlim(0, t[-1])
    finish(fig, "08_walking_torque.png", "Walking at 0.2 m/s stays inside the motor limit",
           f"Contact simulation of the planar robot on a boom, eight steps, {d.total_mass():.2f} kg. Not a hardware measurement.")


def slip(anchored, free):
    fig, ax = plt.subplots(figsize=(10, 5.6))
    fig.subplots_adjust(left=0.10, right=0.96, top=0.82, bottom=0.18)
    for log, color, name, dy in ((free, ORANGE, "rope ends free", 0), (anchored, BLUE, "rope ends anchored", 5)):
        t, y = log.column("t"), np.degrees(np.abs(log.column("stretch")[:, 1]))
        ax.plot(t, y, color=color, lw=2.2)
        ax.text(t[-1], y[-1] + (3 if dy else -14), name, ha="right", fontweight="bold")
    ax.set_xlabel("Time (s)"); ax.set_ylabel("Knee: motor encoder minus joint encoder (deg)")
    ax.set_xlim(0, 7.6); ax.set_ylim(-2, 75)
    finish(fig, "09_anchored_vs_free_rope.png", "A loose rope walks around the drum unless its ends are anchored",
           "Simulated walk at 60 N pretension, right knee. The dual encoders make the slip visible as it builds up.")


def drops():
    heights = np.arange(0.01, 0.0601, 0.005)
    fig, ax = plt.subplots(figsize=(10, 5.6))
    fig.subplots_adjust(left=0.10, right=0.96, top=0.82, bottom=0.18)
    for tension, color in ((150, BLUE), (200, ORANGE), (250, AQUA)):
        low = []
        for h in heights:
            log, _ = gait.run_leg("drop", drop_m=float(h), pretension_n=tension)
            low.append(log.column("slack")[log.column("t") > 0.01].min())
        ax.plot(heights * 1000, low, color=color, lw=2.2, marker="o", ms=8, mec="white", mew=1.5, clip_on=False, zorder=3)
        ax.text(heights[0] * 1000 - 1.2, low[0], f"{tension} N", va="center", ha="right", fontweight="bold")
    ax.text(2.0, 226, "pretension", color=INK2, fontsize=10.5)
    ax.set_xlim(2, 60); ax.set_ylim(0, 240)
    ax.set_xlabel("Drop height (mm)"); ax.set_ylabel("Lowest rope tension during landing (N)")
    finish(fig, "10_drop_test_rope_tension.png", "Harder landings need a tighter rope",
           "Simulated drops of one 4.3 kg leg on a rail. At zero the slack span has let go and the joint loses half its stiffness.")


def mass():
    groups = [("Motors", lambda n: "motor" in n, BLUE), ("Printed parts", lambda n: any(w in n for w in ("drum", "link", "Foot", "frame", "shell", "tray", "cap")), ORANGE),
              ("Electronics, shafts, wiring", lambda n: True, AQUA)]
    fig, ax = plt.subplots(figsize=(10, 4.8))
    fig.subplots_adjust(left=0.19, right=0.95, top=0.72, bottom=0.22)
    for y, count in ((1, 6), (0, 8)):
        items, left = list(d.mass_budget(count)), 0.0
        for name, match, color in groups:
            part = [i for i in items if match(i.name)]
            items = [i for i in items if i not in part]
            kg = sum(i.total_kg for i in part)
            ax.barh(y, kg - 0.03, left=left, height=0.5, color=color, label=name if y else None)
            ax.text(left + kg / 2, y, f"{kg:.1f}", ha="center", va="center", color=INK if color != BLUE else "white", fontweight="bold")
            left += kg
        ax.text(left + 0.12, y, f"{left:.1f} kg", va="center", fontweight="bold")
    ax.axvline(7, color=INK, lw=1.2, ls=(0, (4, 3)), ymax=0.95)
    ax.text(7.08, 1.42, "7 kg target", fontsize=11)
    ax.set_yticks([1, 0], ["6 actuators\n(on the boom)", "8 actuators\n(free walking)"], color=INK)
    ax.tick_params(length=0); ax.grid(axis="y", visible=False)
    ax.set_xlim(0, 12.5); ax.set_ylim(-0.5, 1.6); ax.set_xlabel("Mass without battery (kg)")
    ax.legend(loc="lower left", bbox_to_anchor=(-0.01, 1.0), ncol=3, frameon=False, handlelength=1, handleheight=1)
    finish(fig, "11_mass_budget.png", "The chosen motors put the robot over its mass target",
           "Motor mass is ODrive's published 840 g. Printed mass comes from the CAD at 65 % fill. Electronics and hardware are estimates.")


def wiring():
    """Block diagram of electronics.WIRING."""
    fig, ax = plt.subplots(figsize=(13.6, 8.2))
    fig.subplots_adjust(left=0.02, right=0.98, top=0.90, bottom=0.07)
    ax.set_xlim(0, 136); ax.set_ylim(0, 74); ax.axis("off")
    red, violet = "#c8372d", "#5b6472"

    def zone(x, y, w, h, title):
        ax.add_patch(plt.matplotlib.patches.FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=1.4", fc="#f4f4f2", ec="none"))
        ax.text(x + 1.8, y + h - 2, title, fontsize=12.5, fontweight="bold", va="top")

    def box(x, y, w, h, title, sub="", fc="white"):
        ax.add_patch(plt.matplotlib.patches.FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=0.7", fc=fc, ec="#b5b8bc", lw=1, zorder=3))
        ax.text(x + w / 2, y + h / 2 + (1.35 if sub else 0), title, ha="center", va="center", fontsize=11, fontweight="bold", zorder=4)
        if sub:
            ax.text(x + w / 2, y + h / 2 - 1.5, sub, ha="center", va="center", fontsize=9.5, color=INK2, zorder=4)

    def wire(points, color, lw=2.4, **kw):
        ax.plot(*zip(*points), color=color, lw=lw, solid_joinstyle="round", zorder=2, **kw)

    zone(1, 4, 29, 66, "Power box on the boom post")
    zone(37, 4, 69, 66, "Robot body")
    zone(113, 4, 22, 66, "Each joint")
    # rig
    box(4, 57, 23, 6, "24 V supply"); box(4, 46, 23, 6, "Contactor", "with precharge path")
    box(4, 35, 23, 6, "Main fuse"); box(4, 21, 23, 7, "Regen clamp", "about 1 ohm resistor")
    box(4, 9, 23, 6, "Stop button", "opens the contactor coil")
    for a, b in ((57, 52), (46, 41), (35, 28)):
        wire([(15.5, a), (15.5, b)], red)
    wire([(4, 12), (2.4, 12), (2.4, 49), (4, 49)], violet, 1.6)
    # body
    box(42, 33, 8, 22, "Bus\nbars", fc="#fbe9e6")
    wire([(27, 38), (42, 38)], red)
    ax.text(33.6, 39.2, "boom", ha="center", fontsize=10, color=INK2)
    box(40, 9, 21, 6, "Stop button", "in series with the rig")
    wire([(27, 12), (40, 12)], violet, 1.6)
    box(56, 22, 17, 6, "5 V converter", "5 A"); box(79, 22, 23, 6, "Raspberry Pi 5", "500 Hz control")
    box(79, 10, 10, 6, "IMU"); box(92, 10, 10, 6, "CAN", "2 channels")
    wire([(46, 33), (46, 25), (56, 25)], red); wire([(73, 25), (79, 25)], red)
    wire([(84, 22), (84, 16)], violet, 1.6); wire([(97, 22), (97, 16)], violet, 1.6)
    for k, (leg, y, color) in enumerate((("Right leg, can0", 53, BLUE), ("Left leg, can1", 37, ORANGE))):
        ax.text(55, y + 8.1, leg, fontsize=10.5, color=INK)
        for i, joint in enumerate(("Hip", "Knee", "Ankle")):
            box(55 + 16 * i, y, 13, 6.6, f"{joint} S1", f"node {1 + i + 3 * k}")
            wire([(61.5 + 16 * i, y), (61.5 + 16 * i, y - 2.2)], red, 1.8)
            if i:
                wire([(52 + 16 * i, y + 3.3), (55 + 16 * i, y + 3.3)], color)
        wire([(50, y - 2.2), (93.5, y - 2.2)], red, 1.8)
        lane = 103.0 + 1.6 * (1 - k)
        wire([(102, 13 + 1.4 * (k == 0) - 0.7 * (k == 1)), (lane, 13 + 1.4 * (k == 0) - 0.7 * (k == 1)), (lane, y + 3.3), (100, y + 3.3)], color)
    # joint
    box(116, 50, 16, 7, "M8325s motor", "three phases"); box(116, 35, 16, 7, "Motor encoder", "OA1, RS-485"); box(116, 20, 16, 7, "Joint encoder", "OA1, RS-485")
    for y, color in ((53.5, red), (38.5, violet), (23.5, violet)):
        wire([(109.5, y), (116, y)], color, 2 if color == red else 1.6)
    wire([(109.5, 23.5), (109.5, 53.5)], "#b5b8bc", 1.4)
    ax.text(109.5, 56, "from\neach S1", ha="center", fontsize=10, color=INK2)
    for x, color, text in ((37, red, "Power"), (48, BLUE, "CAN, right leg"), (65, ORANGE, "CAN, left leg"), (82, violet, "Signals")):
        wire([(x, 1.4), (x + 3.2, 1.4)], color, 3)
        ax.text(x + 4.2, 1.4, text, va="center", fontsize=10.5)
    finish(fig, "13_wiring.png", "Motor controllers ride in the body, power stays on the boom",
           "Planned wiring, not yet built. Connector and wire sizes are listed by: capstan-biped electronics --wiring wiring.csv")


def timeline():
    phases = [("1  Single actuator", 1, 5, "torque, stiffness, creep, heat"), ("2  One leg on a rail", 6, 10, "squat, drop, hop"),
              ("3  Planar biped on a boom", 11, 18, "stand, shift weight, walk"), ("4  Hip roll, free walking", 19, 24, "off the boom, on a tether"),
              ("5  Release", 25, 26, "files, parts list, firmware, build log")]
    fig, ax = plt.subplots(figsize=(10, 5))
    fig.subplots_adjust(left=0.27, right=0.95, top=0.82, bottom=0.18)
    for i, (name, a, b, what) in enumerate(phases):
        y = len(phases) - i
        simulated = i in (0, 1, 2)
        ax.barh(y, b - a + 0.94, left=a - 1, height=0.5, color=BLUE if simulated else REST)
        right = a > 18
        ax.text(a - 1.4 if right else b + 0.4, y, what, va="center", ha="right" if right else "left", fontsize=11.5, color=INK2)
    ax.set_yticks(range(5, 0, -1), [p[0] for p in phases], color=INK)
    ax.tick_params(length=0); ax.grid(axis="y", visible=False)
    ax.set_xlim(0, 26); ax.set_xticks([0, 5, 10, 18, 24, 26]); ax.set_xlabel("Weeks")
    finish(fig, "12_build_plan.png", "Six months, five phases, one bench test before any leg",
           "Blue phases already have a simulation in the repository. No hardware has been built yet.")


if __name__ == "__main__":
    log, _, _ = gait.run_walk()
    hop, _ = gait.run_leg("hop")
    late = log.column("t") > 0.2
    torque_limits(log.column("peak_torque")[late].max(), hop.column("peak_torque")[hop.column("t") > 0.05, 1].max())
    walking_loads(log)
    slip(gait.run_walk(pretension_n=60)[0], gait.run_walk(pretension_n=60, drive=Transmission(anchored=False))[0])
    drops()
    mass()
    timeline()
    wiring()
