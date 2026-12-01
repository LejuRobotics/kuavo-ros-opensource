#!/usr/bin/env python3
"""Partition 120 default-sequence seeds into eight ordered black/white classes."""
import json
from collections import Counter
from pathlib import Path
import sys
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
from robot_competition.common.seeds import DEFAULT_SEED
from robot_competition.tasks.conveyor import BELT_X, BOX_HALF
from robot_competition.tasks.appearance import switch_colors

low, high = BELT_X[0] + .02 + BOX_HALF, BELT_X[1] - .02 - BOX_HALF
groups, geometry = {}, {}
for seed in range(DEFAULT_SEED, DEFAULT_SEED + 120):
    x = np.random.RandomState(seed).uniform(low, high, 3)
    bands = np.minimum(((x - low) / ((high - low) / 3)).astype(int), 2)
    delta = np.diff(x)
    category = (("near", "middle", "far")[bands[0]] if len(set(bands)) == 1
                else "outward" if np.all(delta > 0)
                else "inward" if np.all(delta < 0) else "reversal")
    colors = switch_colors(seed)
    key = "".join("B" if color == "black" else "W" for color in colors)
    case = dict(seed=seed, spawn_x=x.tolist(), colors=colors, geometry=category, color_class=key)
    groups.setdefault(key, []).append(case)
    geometry.setdefault(category, []).append(case)

def stress(case):
    x = case["spawn_x"]
    return sum(abs(v) for v in np.diff(x)) + high - min(x)

# Cover rare geometry first while keeping exactly two representatives per color class.
selected = []
counts = Counter()
for category, cases in sorted(geometry.items(), key=lambda item: (len(item[1]), item[0])):
    for _ in range(min(2, len(cases))):
        available = [c for c in cases if c not in selected and counts[c["color_class"]] < 2]
        assert available, "cannot cover geometry within the two-per-color budget: " + category
        case = max(available, key=lambda c: (stress(c), -c["seed"]))
        selected.append(case)
        counts[case["color_class"]] += 1
for key, cases in sorted(groups.items()):
    while counts[key] < 2:
        available = [c for c in cases if c not in selected]
        previous = [c for c in selected if c["color_class"] == key]
        def rank(case):
            separation = min((np.linalg.norm(np.array(case["spawn_x"]) - c["spawn_x"])
                              for c in previous), default=0)
            return separation, stress(case), -case["seed"]
        case = max(available, key=rank)
        selected.append(case)
        counts[key] += 1

selection = {key: [c["seed"] for c in selected if c["color_class"] == key] for key in sorted(groups)}
coverage = Counter(c["geometry"] for c in selected)
assert len(groups) == 8 and all(len(v) == 2 for v in selection.values())
assert len({c["seed"] for c in selected}) == 16
assert all(coverage[key] >= min(2, len(cases)) for key, cases in geometry.items())
print(json.dumps(dict(seed_start=DEFAULT_SEED, seed_count=120, range_m=[low, high],
                     band_edges_m=np.linspace(low, high, 4).tolist(),
                     selection=selection, geometry_population={k: len(v) for k,v in geometry.items()},
                     geometry_coverage=dict(coverage), groups=groups), indent=2))
