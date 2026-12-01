"""Optional diagnostic disk I/O; score persistence never uses this helper."""
import contextlib
import json
import subprocess
from pathlib import Path


@contextlib.contextmanager
def diagnostic_io(mode, label):
    try:
        yield
    except OSError as error:
        if mode != "eval":
            raise
        print("[WARN][eval 日志] {}：{}；继续运行。".format(label, error), flush=True)


@contextlib.contextmanager
def diagnostic_log(path, mode, file_mode="a"):
    stream = None
    with diagnostic_io(mode, path):
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        stream = path.open(file_mode)
    try:
        # None makes subprocess stdout inherit the terminal when disk logging fails.
        yield stream
    finally:
        if stream is not None:
            with diagnostic_io(mode, path):
                stream.close()


def source_revision(root):
    """A release archive has no Git directory; provenance must not stop control."""
    root = Path(root)
    if (root / ".git").exists():
        try:
            return subprocess.check_output(
                ["git", "-C", str(root), "rev-parse", "HEAD"], text=True,
                stderr=subprocess.DEVNULL).strip()
        except (OSError, subprocess.CalledProcessError):
            pass
    try:
        return (root / ".version/GIT_COMMIT").read_text().strip()
    except OSError:
        pass
    try:
        manifest = json.loads((root / "installed/4pro/release.json").read_text())
        if isinstance(manifest, dict) and isinstance(manifest.get("revision"), str):
            return manifest["revision"]
    except (OSError, ValueError):
        pass
    return "unknown"
