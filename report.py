from statistics import mean
from collections import Counter


def report(rows, out):
    lines = [
        "# RoboEval / " + rows[0]["engine"],
        "",
        "Paired seeds per condition. Times include only passes. Final error covers completed lifts without collisions or early drops. Tracking covers all attempts until termination.",
        "",
        "| Controller | Scene | N | Lift % | Pass % | Collision % | Mean final mm | Mean tracking RMSE mm | Pass time s |",
        "|---|---|---:|---:|---:|---:|---:|---:|---:|",
    ]
    notes = []
    hints = {
        "no_lift": "Check pose error and available friction at closure.",
        "collision": "Increase vertical clearance before crossing the barrier.",
        "drop": "Inspect acceleration and reduce the load on the grasp.",
        "off_target": "Check pose estimation bias and settling before release.",
    }
    prior = {}
    for name, cond in dict.fromkeys((r["policy"], r["condition"]) for r in rows):
        group = [r for r in rows if (r["policy"], r["condition"]) == (name, cond)]
        n = len(group)
        counts = Counter(r["outcome"] for r in group)
        rate = 100 * counts["pass"] / n

        def avg(field, allowed=counts):
            values = [r[field] for r in group if r["outcome"] in allowed]
            return f"{mean(values):.2f}" if values else "—"

        lines.append(
            f"| {name} | {cond} | {n} | {100*mean(r['lift'] for r in group):.1f} | {rate:.1f} | {100*counts['collision']/n:.1f} | {avg('final_mm',['pass','off_target'])} | {avg('tracking_mm')} | {avg('seconds',['pass'])} |"
        )
        if cond == "nominal":
            prior[name] = rate
        else:
            notes.extend(
                [
                    f"### {name} · stress pass rate change {rate-prior[name]:+.1f} percentage points",
                    "",
                ]
            )
            for key, hint in hints.items():
                if counts[key]:
                    r = next(r for r in group if r["outcome"] == key)
                    notes.append(
                        f"- **{key}** × {counts[key]} (example seed {r['seed']}, final distance {r['final_mm']} mm). {hint}"
                    )
            notes.append("")
    body = "\n".join(lines + ["", "## Failure review", ""] + notes)
    (out / "report.md").write_text(body, encoding="utf8")
    print(body.encode("ascii", "replace").decode())
