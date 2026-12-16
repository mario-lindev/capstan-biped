"""Save simulated motion for the Blender renders. Run: python media/export_motion.py"""
from pathlib import Path

import numpy as np

from capstan_biped import gait
from capstan_biped.robot import Robot, leg_ik

OUT = Path(__file__).parent / "build"
FPS = 30


class Recorder:
    def __init__(self):
        self.pos, self.mat, self.motor, self.tension, self.time, self.names = [], [], [], [], [], None

    def __call__(self, t, robot):
        ids = range(1, robot.model.nbody)
        self.names = [robot.model.body(i).name for i in ids]
        self.pos.append(robot.data.xpos[1:].copy())
        self.mat.append(robot.data.xmat[1:].reshape(-1, 3, 3).copy())
        self.motor.append([r.motor_rad for r in robot.ropes])
        self.tension.append([(r.tight_n, r.slack_n) for r in robot.ropes])
        self.time.append(t)

    def save(self, name):
        np.savez_compressed(OUT / f"{name}.npz", names=self.names, pos=self.pos, mat=self.mat, motor=self.motor,
                            tension=self.tension, time=self.time, fps=FPS)
        print(f"{name}: {len(self.time)} frames")


def main():
    OUT.mkdir(exist_ok=True)
    # 1 kHz control does not divide by 30, so record at 1000 / 33 Hz and play at 30
    for test in ("squat", "hop"):
        rec = Recorder()
        gait.run_leg(test, frame_hz=FPS, on_frame=rec)
        rec.save(test)
    for name, walk in (("walk", gait.Walk(steps=10)), ("fast_walk", gait.Walk(steps=12, step_m=0.16, single_s=0.40, double_s=0.12))):
        rec = Recorder()
        print(gait.run_walk(walk, frame_hz=FPS, on_frame=rec)[1])
        rec.save(name)
    rec = Recorder()
    print(gait.run_stand(push=(1.0, 0.1, 25), seconds=4, frame_hz=FPS, on_frame=rec)[1])
    rec.save("push")
    # Posed, not simulated: one knee swinging, and a standing pose for stills.
    robot, rec = Robot("planar"), Recorder()
    for i in range(240):
        knee = 0.95 - 0.6 * np.cos(2 * np.pi * i / 120)
        robot.set_pose([0, 0.75, 0], np.array([0.35, knee, 0.1, 0.0, 0.5, 0.1]))
        rec(i / FPS, robot)
    rec.save("knee")
    rec = Recorder()
    robot.set_pose([0, 0.447, 0.03], np.concatenate([leg_ik(0.09, -0.388, 0.03), leg_ik(-0.09, -0.365, 0.03)]))
    rec(0, robot)
    rec.save("pose")


if __name__ == "__main__":
    main()
