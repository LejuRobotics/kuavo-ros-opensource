#!/usr/bin/env python3
"""Classify seeds by preferred source/destination; cover near and far reaches."""
import json
import sys
from collections import defaultdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
from robot_competition.tasks.food_boxes import layout


def classify(start=47, count=120):
    groups = defaultdict(list)
    for seed in range(start, start+count):
        positions, order = layout(seed)
        groups[tuple(order[:2])].append(dict(
            seed=seed, positions=positions.tolist(), order=order,
            reach=max(float(x*x+(y+.2)**2) for x,y in positions)))
    result = []
    for (source, destination), cases in sorted(groups.items()):
        selected = [choose(cases,key=lambda case:case["reach"])["seed"] for choose in (min,max)]
        result.append(dict(source=source, destination=destination, count=len(cases),
                           selected=selected, seeds=[case["seed"] for case in cases]))
    return dict(start=start, count=count, classes=result,
                validation_seeds=[seed for group in result for seed in group["selected"]])


if __name__ == "__main__":
    print(json.dumps(classify(), ensure_ascii=False, indent=2))
