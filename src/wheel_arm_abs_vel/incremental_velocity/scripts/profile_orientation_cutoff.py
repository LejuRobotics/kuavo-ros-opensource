#!/usr/bin/env python3
"""Resolve the mapper cutoff in the exact launch overlay order as the velocity IK."""
import sys

import yaml


def orientation_cutoff(*profiles):
    cutoff = 4.0
    for path in profiles:
        if path and path != "none":
            with open(path) as stream:
                params = yaml.safe_load(stream) or {}
            if "hand_orientation_cutoff_hz" in params:
                cutoff = float(params["hand_orientation_cutoff_hz"])
    return cutoff


if __name__ == "__main__":
    print(orientation_cutoff(*sys.argv[1:]))
