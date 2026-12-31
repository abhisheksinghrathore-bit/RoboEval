"""Render a matched pair directly from simulation traces."""

from PIL import Image, ImageDraw, ImageFont
from roboeval import run, fk, L, GOAL
from math import cos, sin
from pathlib import Path
import csv, argparse
from functools import lru_cache


@lru_cache(None)
def font(size):
    for name in ["DejaVuSans.ttf", "arial.ttf"]:
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            pass
    return ImageFont.load_default(size=size)


def label(d, x, y, s, size=16, c="#ecf5fa"):
    d.text((x, y), s, font=font(size), fill=c)


def draw(d, x0, frame):
    stage, (a, b, z), obj, h, t = frame

    def pt(x, y, z=0):
        return (
            int(x0 + 57 + 520 * x + 180 * y),
            int(261 + 135 * x - 245 * y - 440 * z),
        )

    def block(x, y, z, w, l, height, colors):
        def corners(k):
            return [
                pt(x + i * w, y + j * l, k)
                for i, j in [(-1, 1), (1, 1), (1, -1), (-1, -1)]
            ]

        lo, hi = corners(z), corners(z + height)
        for i in (1, 2):
            d.polygon([lo[i], lo[i + 1], hi[i + 1], hi[i]], colors[i])
        d.polygon(hi, colors[0])

    for i in range(7):
        d.line([pt(i / 10, -0.3), pt(i / 10, 0.3)], "#233649")
        d.line([pt(0, i / 10 - 0.3), pt(0.6, i / 10 - 0.3)], "#233649")
    block(*GOAL[:2], 0, 0.045, 0.045, 0.002, ["#257769"] * 3)
    block(0.34, 0, 0, 0.21, 0.012, h, ["#ff927e", "#bd554b", "#783c40"])
    block(
        obj[0],
        obj[1],
        obj[2] - 0.02,
        0.02,
        0.02,
        0.04,
        ["#ffe19d", "#e08c28", "#ffc256"],
    )
    x, y, _ = fk(a, b, z)
    base = pt(0, 0, 0.31)
    elbow = pt(L * cos(a), L * sin(a), 0.31)
    wrist = pt(x, y, 0.31)
    d.line([pt(0, 0), base], "#66839e", 24)
    d.line([wrist, pt(x, y, z + 0.04)], "#849eb5", 8)
    for j in (-1, 1):
        off = j * (0.024 if stage in ("close", "lift", "carry", "lower") else 0.039)
        d.line(
            [pt(x, y, z + 0.04), pt(x, y + off, z + 0.04), pt(x, y + off, z - 0.016)],
            "#64e4d3",
            5,
        )
    d.line([base, elbow, wrist], "#d6e3ef", 16)
    for cx, cy in (base, elbow, wrist):
        d.ellipse([cx - 11, cy - 11, cx + 11, cy + 11], "#23465b", "#bccfde", 3)
        d.ellipse([cx - 4, cy - 4, cx + 4, cy + 4], "#62ddcb")
    label(d, x0 + 25, 396, f"{t:.2f} s    /    {stage.upper()}", 15, "#aac5d9")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--seed", type=int, default=0)
    args = parser.parse_args()
    out = Path("results/reduced")
    traces = [[], []]
    pair = ["direct", "reference"]
    results = [run(args.seed, True, name, trace=tr) for name, tr in zip(pair, traces)]
    frames = []
    for i in range(max(map(len, traces))):
        im = Image.new("RGB", (900, 445), "#0d1928")
        d = ImageDraw.Draw(im)
        label(d, 25, 16, "RoboEval   /   Pick & place", 23)
        label(
            d,
            586,
            23,
            f"REDUCED MODEL    /    STRESS    /    {args.seed:03}",
            14,
            "#91adca",
        )
        d.line((450, 65, 450, 418), "#304559")
        for x, tr, r in zip([0, 450], traces, results):
            draw(d, x, tr[min(i, len(tr) - 1)])
            label(d, x + 25, 67, r["policy"].capitalize(), 20)
            if i >= len(tr) - 1:
                label(
                    d,
                    x + 270,
                    66,
                    r["outcome"].upper(),
                    19,
                    "#62ddcb" if r["outcome"] == "pass" else "#ff927e",
                )
        frames.append(im)
    frames[0].save(
        out / f"pair-{args.seed}.gif",
        save_all=True,
        append_images=frames[1:],
        duration=[40] * (len(frames) - 1) + [1600],
        loop=0,
    )
    with (out / "trials.csv").open() as f:
        rows = list(csv.DictReader(f))
    im = Image.new("RGB", (850, 300), "#0d1928")
    d = ImageDraw.Draw(im)
    label(d, 28, 20, "Randomized trials   /   Outcome by controller", 23)
    colors = ["#5bdbc0", "#fc8c76", "#edbe61", "#92adfb", "#ca97e2"]
    keys = ["pass", "collision", "no_lift", "off_target", "drop"]
    for i, key in enumerate(keys):
        x = 30 + i * 157
        d.rectangle([x, 78, x + 12, 90], colors[i])
        label(d, x + 20, 73, key.replace("_", " "), 16)
    for j, name in enumerate(dict.fromkeys(r["policy"] for r in rows)):
        vals = [
            r["outcome"]
            for r in rows
            if r["condition"] == "stress" and r["policy"] == name
        ]
        y = 120 + j * 55
        label(d, 28, y + 3, name.capitalize(), 18)
        x = 160
        for key, c in zip(keys, colors):
            end = x + 570 * vals.count(key) / len(vals)
            if end > x:
                d.rectangle([x, y, end - 1, y + 29], c)
            x = end
        label(d, 748, y + 4, f"{100*vals.count('pass')/len(vals):.0f}%", 18)
    im.save(out / "outcomes.png")


if __name__ == "__main__":
    main()
