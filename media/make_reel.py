"""Cut the rendered clips into one captioned 1080p film.

Run: python media/make_reel.py     (needs ffmpeg, pillow, fonttools, brotli and the Blender frames in media/build)
"""
import io
import json
import shutil
import subprocess
from pathlib import Path

from fontTools.ttLib import TTFont
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).parent
FRAMES, PUBLIC = ROOT / "build" / "frames", ROOT.parent / "public"
FFMPEG = shutil.which("ffmpeg") or str(Path.home() / ".local/bin/ffmpeg")
W, H, FPS, EDGE = 1920, 1080, 30, 96
NIGHT, PALE, ORANGE, BLUE, ROPE = (16, 18, 21), (240, 240, 236), (244, 106, 28), (31, 95, 224), (109, 162, 255)

# clip, heading, second line, extra seconds held on the last frame
CUTS = [
    ("fast_walk", "A walking robot driven by rope", "Six joints, 2 mm Dyneema, no gearboxes. 0.31 m/s", 0),
    ("explode", "One joint, two drums", "A 10 mm drum pulls an 80 mm drum, 8:1", 1.6),
    ("knee", "Both rope ends are anchored", "One side tightens as the other relaxes", 0),
    ("bay", "Two buses for six motors", "Six ODrive S1 controllers, a Raspberry Pi 5, 500 commands a second", 1.8),
    ("walk", "Walking at 0.2 m/s", "Peak joint torque 8.2 N·m", 0),
    ("push", "A shove from behind", "It stays up after 2.5 N·s from behind, or 2.0 N·s from the front", 0),
    ("squat", "One leg on a rail", "The second thing to build, after one actuator", 0),
    ("hop", "Landing is the hard part", "The looser side drops to 9.8 N but never goes slack", 1.0),
]
POSED = {"knee": "Posed CAD", "explode": "CAD", "bay": "CAD"}


def font(name, size, weight):
    face = TTFont(PUBLIC / "fonts" / f"{name}.woff2")
    face.flavor = None
    data = io.BytesIO()
    face.save(data)
    data.seek(0)
    made = ImageFont.truetype(data, size)
    made.set_variation_by_axes([weight])
    return made


HEAD, BODY, TAG = font("sofia-sans-extra-condensed-latin", 112, 800), font("sofia-sans-latin", 36, 500), font("sofia-sans-latin", 26, 600)


def ease(u):
    return 1 - (1 - min(1, max(0, u))) ** 4


def shade():
    """Dark ceiling behind the captions, so the feet stay in view."""
    ramp = Image.new("L", (1, H))
    for y in range(H):
        ramp.putpixel((0, y), int(225 * max(0, 1 - y / (0.46 * H)) ** 0.8))
    layer = Image.new("RGBA", (W, H), (*NIGHT, 255))
    layer.putalpha(ramp.resize((W, H)))
    return layer


SHADE = shade()


def caption(frame, head, line, clip, t):
    """Heading and one line, rising into place over the first half second."""
    if clip != "explode":
        frame.alpha_composite(SHADE)
    for text, face, y, late in ((head, HEAD, 48, 0.10), (line, BODY, 180, 0.20)):
        u = ease((t - late) / 0.6)
        if u > 0:
            layer = Image.new("RGBA", (W, 170), (*PALE, 0))
            ImageDraw.Draw(layer).text((EDGE, 10), text, font=face, fill=(*PALE, int(255 * u)))
            frame.alpha_composite(layer, (0, int(y + 26 * (1 - u))))
    text = POSED.get(clip, "Simulation")
    layer = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    draw = ImageDraw.Draw(layer)
    wide = draw.textlength(text, font=TAG)
    draw.rounded_rectangle((W - EDGE - wide - 36, 64, W - EDGE, 116), 10, fill=(*NIGHT, 215))
    draw.text((W - EDGE - wide - 18, 74), text, font=TAG, fill=PALE)
    frame.alpha_composite(layer)


def trace(frame, data, t):
    """Knee rope tension, drawn in step with the hop."""
    x0, y0, x1, y1 = W - EDGE - 640, 300, W - EDGE, 690
    layer = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    draw = ImageDraw.Draw(layer)
    draw.rounded_rectangle((x0, y0, x1, y1), 14, fill=(*NIGHT, 250))
    left, right, top, low = x0 + 96, x1 - 30, y0 + 80, y1 - 40
    draw.text((x0 + 30, y0 + 22), "Knee rope tension", font=TAG, fill=PALE)
    for n in (0, 150, 300):
        y = low - n / 300 * (low - top)
        draw.line((left, y, right, y), fill=(255, 255, 255, 45), width=2)
        draw.text((left - 14, y), f"{n} N" if n == 300 else str(n), font=TAG, fill=(190, 192, 196), anchor="rm")
    now = t * data["video_rate"]
    for column, color in ((2, ORANGE), (1, ROPE)):
        points = [(left + r[0] / data["seconds"] * (right - left), low - r[column] / 300 * (low - top)) for r in data["rows"] if r[0] <= now]
        if len(points) > 1:
            draw.line(points, fill=color, width=5, joint="curve")
            x, y = points[-1]
            draw.ellipse((x - 8, y - 8, x + 8, y + 8), fill=color)
    frame.alpha_composite(layer)


def picture(path, clip):
    image = Image.open(path)
    if clip != "explode":
        return image.convert("RGBA").resize((W, H))
    ground = Image.new("RGBA", (W, H), (*BLUE, 255))
    ground.alpha_composite(image.convert("RGBA").resize((1440, 1080), Image.LANCZOS), (W - 1440, 0))
    return ground


def end_card(t):
    frame = Image.new("RGBA", (W, H), (*NIGHT, 255))
    for text, face, y, late in (("Next: build one joint and measure it", HEAD, 400, 0.1), ("Everything in this film is simulation or CAD. No hardware exists yet.", BODY, 560, 0.25),
                                ("github.com/mario-lindev/capstan-biped", BODY, 620, 0.35)):
        u = ease((t - late) / 0.6)
        layer = Image.new("RGBA", (W, 170), (*PALE, 0))
        ImageDraw.Draw(layer).text((EDGE, 10), text, font=face, fill=(*PALE, int(255 * u)))
        frame.alpha_composite(layer, (0, int(y + 26 * (1 - u))))
    return frame


def main():
    target = ROOT.parent / "upload" / "15_film.mp4"
    target.parent.mkdir(exist_ok=True)
    hop = json.loads((PUBLIC / "media" / "hop.json").read_text())
    encoder = subprocess.Popen([FFMPEG, "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-",
                                "-c:v", "libx264", "-preset", "slow", "-crf", "17", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(target)], stdin=subprocess.PIPE)
    seconds = 0
    for clip, head, line, hold in CUTS:
        files = sorted((FRAMES / clip).glob("*.png"))
        if not files:
            print("no frames for", clip)
            continue
        files += files[-1:] * int(hold * FPS)
        for i, path in enumerate(files):
            frame = picture(path, clip)
            if clip == "hop":
                trace(frame, hop, min(i, len(files) - int(hold * FPS) - 1) / FPS)
            caption(frame, head, line, clip, i / FPS)
            encoder.stdin.write(frame.convert("RGB").tobytes())
        seconds += len(files) / FPS
        print(clip, len(files))
    for i in range(4 * FPS):
        encoder.stdin.write(end_card(i / FPS).convert("RGB").tobytes())
    encoder.stdin.close()
    if encoder.wait():
        raise SystemExit("ffmpeg failed")
    print(f"{target.name}: {seconds + 4:.1f} s, {target.stat().st_size / 1e6:.0f} MB")


if __name__ == "__main__":
    main()
