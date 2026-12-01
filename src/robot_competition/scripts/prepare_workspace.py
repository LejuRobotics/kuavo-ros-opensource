#!/usr/bin/env python3
"""Compose the 4Pro source view without modifying the 5W source tree."""
from pathlib import Path
import os
import shutil

GENERATED = Path("ocs2/ocs2_robotic_assets/include/ocs2_robotic_assets/package_path.h")


def merge(base, overlay, output, relative=Path()):
    if output.is_symlink():
        output.unlink()
    output.mkdir(parents=True, exist_ok=True)
    names = {p.name for root in (base, overlay) if root.is_dir() for p in root.iterdir()}
    if relative == Path():
        names.discard("openlet_4pro_overlay")
    for child in output.iterdir():
        if child.name not in names and relative / child.name != GENERATED:
            raise RuntimeError("Unexpected generated source entry: " + str(child))
    for name in sorted(names):
        original, override, target = base / name, overlay / name, output / name
        entry = relative / name
        if entry == GENERATED:
            if target.is_symlink():
                target.unlink()
            if not target.exists():
                shutil.copy2(original, target)
        elif override.is_dir() or entry in GENERATED.parents:
            merge(original, override, target, entry)
        else:
            source = override if override.exists() else original
            link_target = os.path.relpath(source, target.parent)
            if target.is_symlink() and os.readlink(target) == link_target:
                continue
            if target.is_symlink():
                target.unlink()
            if target.exists():
                raise RuntimeError("Refusing to overwrite generated source entry: " + str(target))
            target.symlink_to(link_target, target_is_directory=source.is_dir())


def prepare(root, output=None):
    root = Path(root)
    output = Path(output) if output else root / ".competition/src"
    merge(root / "src", root / "src/openlet_4pro_overlay/src", output)
    return output


if __name__ == "__main__":
    print(prepare(Path(__file__).resolve().parents[3]))
