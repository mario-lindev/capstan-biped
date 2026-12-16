"""Prepare the website's pictures, video and data from the renders and the simulation.

Run: PYTHONPATH=src python media/build_site.py     (needs ffmpeg, and the Blender frames in media/build)
"""
import json
import shutil
import subprocess
from pathlib import Path

import numpy as np
from PIL import Image

from capstan_biped import gait

ROOT = Path(__file__).parent
BUILD, OUT = ROOT / "build", ROOT.parent / "public" / "media"
FFMPEG = shutil.which("ffmpeg") or str(Path.home() / ".local/bin/ffmpeg")


def video(clip, width, crf=24, poster=-1):
    frames = sorted((BUILD / "frames" / clip).glob("*.png"))
    if not frames:
        return print("no frames for", clip)
    for name, size in ((clip, width), (f"{clip}-small", 960)):
        subprocess.run([FFMPEG, "-y", "-loglevel", "error", "-framerate", "30", "-start_number", str(int(frames[0].stem)),
                        "-i", str(frames[0].parent / "%04d.png"), "-vf", f"scale={size}:-2:flags=lanczos", "-c:v", "libx264",
                        "-preset", "slow", "-crf", str(crf), "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(OUT / f"{name}.mp4")], check=True)
    picture(frames[poster], f"{clip}-poster", 1600)


def picture(source, name, width, quality=80):
    image = Image.open(source)
    image = image.convert("RGBA" if image.mode == "RGBA" else "RGB")
    image.resize((width, round(image.height * width / image.width)), Image.LANCZOS).save(OUT / f"{name}.webp", quality=quality, method=6)


def explode():
    """Every second frame at two sizes. The page draws them on a canvas as you scroll."""
    frames = sorted((BUILD / "frames" / "explode").glob("*.png"))
    frames = frames[::2] + ([frames[-1]] if len(frames) % 2 == 0 else [])
    for folder, width in (("explode", 1400), ("explode-small", 800)):
        (OUT / folder).mkdir(exist_ok=True)
        for i, f in enumerate(frames):
            picture(f, f"{folder}/{i:02d}", width, 76)
    print(len(frames), "explode frames")


def hop():
    """Knee rope tension through the hop clip, lowest and highest value in each 10 ms."""
    log, info = gait.run_leg("hop")
    t, low, high = log.column("t"), log.column("slack")[:, 1], log.column("tight")[:, 1]
    first, last = 4 * 0.033, 94 * 0.033            # the part of the run that the clip shows
    rows = []
    for a in np.arange(first, last, 0.01):
        k = (t >= a) & (t < a + 0.01)
        if k.any():
            rows.append([round(float(a - first), 3), round(float(low[k].min()), 1), round(float(high[k].max()), 1)])
    (OUT / "hop.json").write_text(json.dumps({"seconds": round(last - first, 3), "video_rate": 30 * 0.033, "rows": rows}))
    print("hop", len(rows), min(r[1] for r in rows), max(r[2] for r in rows), info["hop_heights_m"])


def model_maps():
    """Baked maps of the live 3D leg: PNG to WebP, with half-size copies for phones."""
    for f in (OUT.parent / "model").glob("*.png"):
        normal = f.stem.endswith("_n")
        image = Image.open(f).convert("RGB" if normal else "L")
        for tag, size in (("", image.width), ("_small", image.width // 2)):
            image.resize((size, size), Image.LANCZOS).save(f.with_name(f"{f.stem}{tag}.webp"), quality=88 if normal else 80, method=6)
        f.unlink()


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    video("fast_walk", 1920, poster=0)
    video("hop", 1600, poster=0)
    video("bay", 1920, poster=0)
    picture(sorted((BUILD / "frames" / "bay").glob("*.png"))[-1], "bay-end", 1920)
    picture(BUILD / "side.png", "side", 1920)
    model_maps()
    explode()
    picture(BUILD / "plate.png", "plate", 1600)
    picture(BUILD / "body.png", "body", 1600)
    hop()
