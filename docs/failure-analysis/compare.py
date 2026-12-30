"""Check the published synthetic and recording-coverage comparisons. Python 3.8+."""
import csv
import random
from pathlib import Path
from statistics import mean

root = Path(__file__).resolve().parent


def read_table(filename):
    with (root / filename).open(newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f, delimiter="\t"))


def paired_interval(deltas):
    # Resample scenes within a single density, keeping both outcomes together.
    # Use the 250th and 9750th zero-indexed order statistics (10,000 draws).
    rng = random.Random(127)
    n = len(deltas)
    estimates = sorted(sum(rng.choices(deltas, k=n)) / n for _ in range(10000))
    return estimates[250], estimates[9750]


def describe(filename, start, n):
    table = read_table(filename)
    assert len(table) == 3 * n
    for shots in (30, 100, 300):
        group = [row for row in table if int(row["shots"]) == shots]
        assert [int(row["seed"]) for row in group] == list(range(start, start + n))
        counts = {k: [int(r[k]) for r in group] for k in group[0] if k not in ("shots", "seed")}
        assert all(min(v) >= 0 for v in counts.values())
        print(filename, shots, "shots")
        for name, values in counts.items():
            print(f"  {name:12} mean {mean(values):.4f}   clean {values.count(0)}/{n}")
        if filename == "closed.tsv":
            # Positive values favour the full planner.
            delta = [a - b for a, b in zip(counts["cma500"], counts["beam"])]
            wins = sum(d > 0 for d in delta)
            ties = delta.count(0)
            lo, hi = paired_interval(delta)
            print(f"  Fewer/equal/more: {wins}/{ties}/{n-wins-ties}. "
                  f"Mean difference {mean(delta):.4f}, paired interval [{lo:.4f}, {hi:.4f}]")
            assert (wins, ties, sum(delta)) == {
                30: (9, 141, 9), 100: (118, 30, 228), 300: (126, 10, 573)
            }[shots]
        else:
            mismatch = sum(a != b for a, b in zip(counts["beam"], counts["leg_rescore"]))
            assert mismatch == {30: 0, 100: 84, 300: 39}[shots]
            print(f"  Summary differs from full forecast: {mismatch}/{n}")
            assert sum(counts["beam+cma500"]) == {30: 0, 100: 109, 300: 1276}[shots]


if __name__ == "__main__":
    maps = read_table("maps.tsv")
    assert len({r["map"] for r in maps}) == len(maps) == 24
    assert sum(int(r["tuneClips"]) for r in maps) == 876
    assert sum(int(r["checkClips"]) for r in maps) == 332
    assert sum(int(r["frames"]) for r in maps) == 463732
    seconds = sum(float(r["durationS"]) for r in maps)
    assert round(seconds, 1) == 28753.7
    for m, expected in {"Moonlight Village": (212, 5),
                        "Advanced Kogbold Steamworks": (31, 1)}.items():
        row = next(r for r in maps if r["map"] == m)
        assert tuple(int(row["tune" + k]) + int(row["check" + k])
                     for k in ("Clips", "Sessions")) == expected
    print(f"24 map labels, 1,208 clips, {seconds / 3600:.2f} hours of indexed clips.")
    clips = read_table("coverage.tsv")
    assert len(clips) == 16
    assert {(int(r["clip"]), int(r["seed"])) for r in clips} == {
        (c, s) for c in range(1, 9) for s in (1, 2)}
    assert all(float(r["commonMs"]) == min(float(r["msA"]), float(r["msB"])) for r in clips)
    clipped = sum(r[k] == "True" for r in clips for k in ("stoppedA", "stoppedB"))
    ties = sum(float(r["lossA"]) == float(r["lossB"]) for r in clips)
    assert (clipped, ties) == (31, 12)
    print(f"Coverage limit in {clipped}/32 runs, {ties}/16 pairs tied.")
    describe("closed.tsv", 1000, 150)
    describe("open.tsv", 5000, 200)
