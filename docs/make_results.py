"""Run the headline simulations and write docs/results.json.

Each robot result is repeated at half the time step. If the two disagree, the
number is not trustworthy and must not be quoted.

    python docs/make_results.py      (needs the `sim` extra)
"""
import json
from pathlib import Path

import numpy as np

from capstan_biped import design as d, electronics, gait, robot
from capstan_biped.model import Transmission

FREE = Transmission(anchored=False)
BASE_DT, BASE_STEPS = robot.DT, robot.CONTROL_STEPS


def power_numbers(log):
    """Motor shaft power plus copper loss. Iron loss, controllers and the computer are not included."""
    steady = log.column("t") > 0.2
    motor = log.column("motor")[steady]
    total = electronics.electrical_power(motor, log.column("motor_speed")[steady]).sum(1)
    return {"mean_motor_w": round(float(total.mean()), 1), "peak_motor_w": round(float(total.max())),
            "peak_regen_w": round(float(max(0, -total.min()))),
            "rms_motor_a": round(float(np.sqrt((motor ** 2).mean(0)).max() / d.MOTOR_KT_NM_A), 1)}


def control_rates():
    """Does the 0.2 m/s walk survive a slower control loop?"""
    out, steps = {}, gait.CONTROL_STEPS
    for hz in (1000, 500, 250, 200):
        gait.CONTROL_STEPS = round(1 / (hz * robot.DT))
        gait.TICK = 1 / hz
        out[f"{hz} Hz"] = "falls" if gait.run_walk()[1]["fell"] else "walks"
    gait.CONTROL_STEPS, gait.TICK = steps, steps * robot.DT
    return out


def walk_numbers(walk=gait.Walk(), **kwargs):
    log, result, _ = gait.run_walk(walk, **kwargs)
    steady = log.column("t") > 0.2          # skip the moment the robot is set down
    return {"speed_m_s": round(walk.speed_m_s, 3), "fell": result["fell"], "distance_m": round(result["distance_m"], 3),
            "peak_joint_nm": [round(float(v), 1) for v in log.column("peak_torque")[steady].max(0)[:3]],
            "peak_motor_nm": round(float(np.abs(log.column("motor")[steady]).max()), 2),
            "min_tension_n": round(float(log.column("slack")[steady].min()), 1),
            "max_tension_n": round(float(log.column("tight")[steady].max()), 1),
            "max_pitch_deg": round(float(np.degrees(np.abs(log.column("qpos")[:, 2]).max())), 2),
            "rope_slip_deg": round(float(np.degrees(np.abs(log.rows[-1]["stretch"]).max())), 1), **power_numbers(log)}


def leg_numbers(test, **kwargs):
    log, result = gait.run_leg(test, **kwargs)
    steady = log.column("t") > 0.05
    return {"hop_heights_mm": [round(1000 * h, 1) for h in result["hop_heights_m"]],
            "peak_knee_nm": round(float(log.column("peak_torque")[steady, 1].max()), 1),
            "peak_ground_n": round(float(log.column("peak_force")[steady].max())),
            "min_tension_n": round(float(log.column("slack")[steady].min()), 1), **power_numbers(log)}


def largest_push(sign):
    """Largest 0.1 s push, in N s, the standing robot survives without stepping."""
    best = 0.0
    for newtons in range(10, 60, 5):
        if gait.run_stand(push=(1.0, 0.1, sign * newtons))[1]["fell"]:
            break
        best = newtons * 0.1
    return best


def run():
    return {
        "walk": walk_numbers(),
        "fast_walk": walk_numbers(gait.Walk(step_m=0.16, single_s=0.40, double_s=0.12)),
        "walk_pretension_75n": walk_numbers(pretension_n=75),
        "walk_pretension_60n": walk_numbers(pretension_n=60),
        "walk_free_ends_60n": walk_numbers(pretension_n=60, drive=FREE),
        "squat": leg_numbers("squat"),
        "hop": leg_numbers("hop"),
        "drop_30mm": leg_numbers("drop", drop_m=0.03),
        "drop_50mm": leg_numbers("drop", drop_m=0.05),
        "drop_50mm_250n": leg_numbers("drop", drop_m=0.05, pretension_n=250),
        "push_forward_n_s": largest_push(1),
        "push_back_n_s": largest_push(-1),
        "control_rate": control_rates(),
    }


def set_step(divide):
    robot.DT = BASE_DT / divide
    gait.CONTROL_STEPS = BASE_STEPS * divide


if __name__ == "__main__":
    coarse = run()
    set_step(2)
    fine = run()
    set_step(1)
    out = {"note": "Simulation only. No hardware exists.", "mass_kg": {"6 actuators": round(d.total_mass(6), 2),
           "8 actuators": round(d.total_mass(8), 2)}, "time_step_s": BASE_DT, "results": coarse, "half_step": fine}
    (Path(__file__).parent / "results.json").write_text(json.dumps(out, indent=1) + "\n")
    for name in coarse:
        print(name, "\n   ", coarse[name], "\n   ", fine[name])
