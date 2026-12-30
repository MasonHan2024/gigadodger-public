"""Recompute the figures in the note from the saved 14a decisions. Python 3.8+."""
from collections import defaultdict
from csv import DictReader
from decimal import Decimal
from pathlib import Path

groups = defaultdict(dict)
with Path(__file__).with_name("decisions.csv").open(newline="") as f:
    for record in DictReader(f):
        r = {k: Decimal(v) if k in ("baseCost", "cost") else int(v)
             for k, v in record.items()}
        case, cap = r["case"], r["limit"]
        assert case not in groups[cap]
        assert all(r[k] in (0, 1) for k in ("limited", "fixed", "audit", "changed"))
        assert 0 <= r["wins"] <= r["tried"] <= cap
        assert 0 <= r["hits"] <= r["baseHits"]
        assert r["cost"] <= r["baseCost"]
        assert (r["cost"] < r["baseCost"]) == (r["wins"] > 0)
        if r["audit"]:
            assert r["fixed"] and not r["limited"]
        else:
            assert r["tried"] == 0
        if not r["wins"]:
            assert r["hits"] == r["baseHits"] and not r["changed"]
        groups[cap][case] = r

base = groups[0]
assert set(groups) == {0, 8, 24, 72, 128, 512, 4096}
assert set(base) == set(range(1, 317))
print("cap  rescored  total_tried  max_tried  better  changed  fewer  contacts")
rescored = {i for i, r in groups[8].items() if r["audit"]}
for cap, rows in sorted(groups.items()):
    assert rows.keys() == base.keys()
    assert all(r[k] == base[i][k] for i, r in rows.items()
               for k in ("baseHits", "baseCost", "limited", "fixed"))
    eligible = {i for i, r in rows.items() if r["audit"]}
    assert eligible == (rescored if cap else set())
    better = {i for i, r in rows.items() if r["cost"] < r["baseCost"]}
    changed = {i for i, r in rows.items() if r["changed"]}
    fewer = {i for i, r in rows.items() if r["hits"] < r["baseHits"]}
    tried = [r["tried"] for r in rows.values()]
    contacts = sum(r["hits"] for r in rows.values())
    print(f"{cap:4} {len(eligible):9} {sum(tried):12} {max(tried):10}"
          f" {len(better):7} {len(changed):8} {len(fewer):6} {contacts:9}")
    if cap:
        # Observed nesting for this pilot only. Fewer contacts need not
        # imply a changed first action in a different experiment.
        assert fewer <= changed <= better <= eligible
        assert fewer == {107, 154}
    if cap == 128:
        same_move = better - changed
        moved_clear = changed - fewer
        counts = (len(eligible - better), len(same_move), len(moved_clear), len(fewer))
        assert counts == (67, 19, 7, 2)
        assert all(rows[i]["baseHits"] == rows[i]["hits"] == 0 for i in moved_clear)
        assert 101 in same_move and 180 in moved_clear
        assert sum(r["wins"] for r in rows.values()) == 41
        print("At 128: unchanged, cheaper with same command, changed while clear, fewer:", counts)
        print("Accepted replacements:", sum(r["wins"] for r in rows.values()))

initial = {i for i, r in base.items() if r["baseHits"] > 0}
skipped = initial - rescored
limited = {i for i in skipped if base[i]["limited"]}
other = skipped - limited
assert all(not base[i]["fixed"] for i in other)
print("Starts with predicted contacts:", len(initial))
print("Rescored with contacts:", len(initial & rescored), "without:", len(rescored - initial))
print("Skipped with contacts:", len(skipped), "limited:", len(limited),
      "remaining without fixed plan:", len(other))
print("Contacts outside the pass:", sum(base[i]["baseHits"] for i in skipped))
assert (len(initial), len(rescored), len(rescored & initial)) == (61, 95, 15)
assert (len(limited), len(other)) == (29, 17)
for cap, expected in [(0, (66, 19)), (128, (66, 17))]:
    rows = groups[cap]
    outside = sum(rows[i]["hits"] for i in skipped)
    inside = sum(rows[i]["hits"] for i in rescored)
    assert (outside, inside) == expected
    print(f"Cap {cap}: {outside} + {inside} = {outside + inside} contacts")
for i in (107, 154):
    print("Case", i, "contacts:", base[i]["baseHits"], "->", groups[8][i]["hits"])
