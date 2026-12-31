"""Change just the measurement count in the reference controller."""

from dataclasses import replace
from pathlib import Path
import csv
from policies import reference, POLICIES
from roboeval import run


def main():
    POLICIES["single"] = lambda obs, h: replace(reference(obs, h), samples=1)
    out = Path("results/reduced")
    out.mkdir(parents=True, exist_ok=True)
    with (out / "ablation.csv").open("w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(["seed", "single", "nine"])
        pairs = [
            tuple(run(seed, True, k)["outcome"] for k in ("single", "reference"))
            for seed in range(100)
        ]
        for i, pair in enumerate(pairs):
            writer.writerow([i, *pair])
        for k, vals in zip(["single", "nine"], zip(*pairs)):
            print(k, vals.count("pass"), "passes")
        print("Recovered", sum(a != "pass" and b == "pass" for a, b in pairs))
        print("Regressed", sum(a == "pass" and b != "pass" for a, b in pairs))


if __name__ == "__main__":
    main()
