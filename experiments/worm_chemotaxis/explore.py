"""Post-hoc analysis, not part of PROTOCOL.md: which flocking force matters?

Attraction only.  Writes EXPLORATORY.md.
"""
from pathlib import Path

from model import FORCE_RATIO, Condition, simulate
from run import PLATES, column, differs, interval

HERE = Path(__file__).resolve().parent


def plates(cond):
    return [simulate(cond, seed) for seed in range(PLATES)]


def main():
    baseline = column(plates(Condition()), "ci")
    cases = [("coupling code with negligible force", Condition(force=1e-12))]
    for k in (0.003, 0.01):
        for index, name in enumerate(("cohesion", "alignment", "separation")):
            ratio = tuple(v if i == index else 0.0 for i, v in enumerate(FORCE_RATIO))
            cases.append((f"{name} only, k={k}", Condition(force=k, ratio=ratio)))
    lines = [
        "# Exploratory results (post hoc, not in the protocol)", "",
        "Attraction, both responses, 40 plates. The reference is the run without forces.", "",
        "| Condition | Chemotaxis index | Difference from reference | Differs | Neighbours |",
        "| --- | --- | --- | --- | --- |",
    ]
    for label, cond in cases:
        rows = plates(cond)
        ci = column(rows, "ci")
        lines.append(f"| {label} | {interval(ci)} | {interval(ci - baseline)} | "
                     f"{differs(ci - baseline)} | {column(rows, 'neighbours').mean():.1f} |")
    text = "\n".join(lines) + "\n"
    (HERE / "EXPLORATORY.md").write_text(text, encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
