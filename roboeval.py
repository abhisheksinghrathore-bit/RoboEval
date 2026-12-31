"""Paired SCARA pick-and-place trials. All coordinates in metres."""

import argparse, csv, math, random, statistics
from pathlib import Path
from dataclasses import dataclass, asdict
from policies import POLICIES

DT = 1 / 240
L, M = 0.32, 0.29
GOAL = (0.37, 0.19, 0.02)
HOME = (0.34, -0.16, 0.18)


def ik(x, y, z):
    c = (x * x + y * y - L * L - M * M) / (2 * L * M)
    if abs(c) > 1 or not 0.015 <= z <= 0.30:
        raise ValueError("Unreachable waypoint")
    b = math.acos(c)
    return math.atan2(y, x) - math.atan2(M * math.sin(b), L + M * c), b, z


def fk(a, b, z):
    return (
        L * math.cos(a) + M * math.cos(a + b),
        L * math.sin(a) + M * math.sin(a + b),
        z,
    )


@dataclass(frozen=True)
class Scene:
    x: float = 0.36
    y: float = -0.19
    mass: float = 0.10
    mu: float = 0.55
    wall: float = 0.04
    sigma: float = 0.001


def scene(seed, stress):
    r = random.Random(seed)
    u = r.uniform
    return (
        Scene(
            u(0.29, 0.43),
            u(-0.23, -0.14),
            u(0.07, 0.25),
            u(0.18, 0.8),
            u(0.025, 0.15),
            u(0.002, 0.018),
        )
        if stress
        else Scene()
    )


def plan(s, seed, fn):
    rng = random.Random(seed + 1000000)
    obs = [(rng.gauss(s.x, s.sigma), rng.gauss(s.y, s.sigma)) for _ in range(9)]
    p = fn(tuple(obs), s.wall)
    if (
        not 1 <= p.samples <= 9
        or not 0 < p.force <= 10
        or not 0 < p.bandwidth <= 50
        or not 0.2 <= p.transit <= 3
    ):
        raise ValueError("Policy outside benchmark limits")
    x, y = map(statistics.mean, zip(*obs[: p.samples]))
    up = (x, y, p.height)
    above = (*GOAL[:2], p.height)
    return p, [
        ("approach", up, 0.6),
        ("descend", (x, y, 0.02), 0.55),
        ("close", (x, y, 0.02), 0.32),
        ("lift", up, 0.65),
        ("carry", above, p.transit),
        ("lower", GOAL, 0.65),
        ("release", GOAL, 0.3),
        ("retreat", above, 0.55),
    ]


class Reduced:
    """Quasistatic pinch, Coulomb load limit and ballistic vertical slip."""

    def __init__(self, s):
        self.s = s
        self.obj = (s.x, s.y, 0.02)
        self.offset = None
        self.v = 0
        self.last = HOME
        self.vz = 0

    def step(self, tip, stage, force, i):
        x, y, z = tip
        vz = (z - self.last[2]) / DT
        az = (vz - self.vz) / DT
        self.last, self.vz = tip, vz
        ox, oy, oz = self.obj
        if (
            stage == "close"
            and i == 48
            and abs(x - ox) <= 0.015
            and abs(y - oy) <= 0.010
            and abs(z - oz) < 0.006
        ):
            self.offset = (ox - x, oy - y, oz - z)
        if stage == "release" or (
            self.offset and 2 * self.s.mu * force < self.s.mass * abs(9.81 + az)
        ):
            self.offset = None
        if self.offset:
            ox, oy, oz = [a + b for a, b in zip(tip, self.offset)]
            self.v = vz
        else:
            self.v -= 9.81 * DT
            oz += self.v * DT
        if oz <= 0.02:
            oz, self.v = 0.02, 0
        self.obj = (ox, oy, oz)
        hit = (abs(y) < 0.055 and z - 0.018 <= self.s.wall) or (
            abs(oy) < 0.032 and oz - 0.02 <= self.s.wall
        )
        return self.obj, hit

    def close(self):
        pass


def run(seed, stress, name, engine="reduced", trace=None):
    s = scene(seed, stress)
    p, plan_steps = plan(s, seed, POLICIES[name])
    if engine == "bullet":
        from bullet import Contact

        world = Contact(s)
    else:
        world = Reduced(s)
    q = list(ik(*HOME))
    vel = [0.0] * 3
    start = HOME
    lifted = hit = dropped = False
    n = err = 0
    try:
        for stage, end, duration in plan_steps:
            steps = round(duration / DT)
            for i in range(steps):
                t = (i + 1) / steps
                u = t * t * t * (10 + t * (-15 + 6 * t))
                target = tuple(a + (b - a) * u for a, b in zip(start, end))
                for j, d in enumerate(ik(*target)):
                    w = p.bandwidth
                    vel[j] += DT * (w * w * (d - q[j]) - 2 * w * vel[j])
                    q[j] += DT * vel[j]
                tip = fk(*q)
                err += math.dist(tip, target) ** 2
                n += 1
                obj, hit = world.step(tip, stage, p.force, i)
                if stage == "lift" and obj[2] >= 0.065:
                    lifted = True
                if lifted and stage in ("lift", "carry") and obj[2] < 0.04:
                    dropped = True
                if trace is not None and (n % 10 == 0 or hit):
                    trace.append((stage, tuple(q), obj, s.wall, n * DT))
                if hit:
                    break
            if hit:
                break
            start = end
    finally:
        world.close()
    distance = math.dist(obj, GOAL) * 1000
    status = (
        "collision"
        if hit
        else (
            "no_lift"
            if not lifted
            else "drop" if dropped else "off_target" if distance > 12 else "pass"
        )
    )
    return dict(
        engine=engine,
        policy=name,
        condition="stress" if stress else "nominal",
        seed=seed,
        **asdict(s),
        **asdict(p),
        lift=int(lifted),
        collision=int(hit),
        outcome=status,
        final_mm=round(distance, 3),
        tracking_mm=round(1000 * math.sqrt(err / n), 3),
        seconds=round(n * DT, 3)
    )


def main():
    a = argparse.ArgumentParser(description=__doc__)
    a.add_argument("--trials", type=int, default=100)
    a.add_argument("--engine", choices=["reduced", "bullet"], default="reduced")
    a.add_argument("--out", type=Path, default=Path("results"))
    args = a.parse_args()
    if args.trials < 1:
        a.error("positive trial count required")
    out = args.out / args.engine
    out.mkdir(exist_ok=True, parents=True)
    rows = [
        run(i, stress, k, args.engine)
        for stress in (False, True)
        for k in POLICIES
        for i in range(args.trials)
    ]
    with (out / "trials.csv").open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    from report import report

    report(rows, out)


if __name__ == "__main__":
    main()
