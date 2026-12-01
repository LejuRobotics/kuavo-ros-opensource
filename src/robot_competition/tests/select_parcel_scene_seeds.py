#!/usr/bin/env python3
"""Cover all-red, all-green and both mixed counts, at two workspace extremes."""
import json
import sys
from collections import defaultdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
from robot_competition.tasks.parcels import layout


def classify(start=47, count=120):
    groups = defaultdict(list)
    for seed in range(start, start + count):
        points, colors, routes = layout(seed)
        groups[routes.count("red")].append(dict(
            seed=seed, positions=points.tolist(), colors=colors, routes=routes,
            reach=float(max(points[:, 0]) + .3 * max(points[:, 1]))))
    classes = []
    for red, cases in sorted(groups.items()):
        order = sorted(cases, key=lambda case: case["reach"])
        classes.append(dict(red_count=red, count=len(cases),
                            selected=[order[0]["seed"], order[-1]["seed"]],
                            cases=cases))
    return dict(start=start, count=count, classes=classes,
                validation_seeds=[seed for group in classes for seed in group["selected"]])


if __name__ == "__main__":
    print(json.dumps(classify(), ensure_ascii=False, indent=2))
