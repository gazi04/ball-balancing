"""One folder per run under logs/: data files + config snapshot + metadata."""

import csv
import json
import subprocess
import time
from pathlib import Path

from .config import REPO_ROOT

LOGS_DIR = REPO_ROOT / "logs"  # not cwd-relative: runs land here from any folder


def _git_state():
    try:
        git = lambda *a: subprocess.run(
            ["git", *a], cwd=REPO_ROOT, capture_output=True, text=True
        ).stdout.strip()
        rev = git("rev-parse", "--short", "HEAD")
        dirty = bool(git("status", "--porcelain"))
        return {"commit": rev or None, "dirty": dirty}
    except OSError:
        return {"commit": None, "dirty": None}


def new_run(tag, cfg, extra_meta=None, root=LOGS_DIR):
    """Create logs/<YYYYmmdd-HHMMSS>_<tag>/ with config.json and meta.json; return its path."""
    run_dir = Path(root) / f"{time.strftime('%Y%m%d-%H%M%S')}_{tag}"
    run_dir.mkdir(parents=True)
    (run_dir / "config.json").write_text(json.dumps(cfg, indent=2))
    meta = {"tag": tag, "started": time.strftime("%Y-%m-%dT%H:%M:%S%z"), "git": _git_state()}
    meta.update(extra_meta or {})
    (run_dir / "meta.json").write_text(json.dumps(meta, indent=2))
    return run_dir


def write_csv(path, rows):
    """Write a list of dicts (same keys) to CSV."""
    if not rows:
        return
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
