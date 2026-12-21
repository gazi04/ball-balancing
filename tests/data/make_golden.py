"""Write tests/data/sim_golden.npz from tests/golden_cases.py (digital twin plan T1).

    uv run python tests/data/make_golden.py

Run it ONLY deliberately (e.g. a numpy upgrade changes floating-point results, or a
sim change that is meant to change the numbers) and never in the same change as a
refactor that must reproduce the old results (T2). Commit the .npz together with the reason.
"""

import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))  # tests/ for golden_cases

from golden_cases import run_all  # noqa: E402

OUT = HERE / "sim_golden.npz"


def main():
    arrays = run_all()
    np.savez_compressed(OUT, **arrays)
    print(f"Wrote {len(arrays)} arrays to {OUT}")


if __name__ == "__main__":
    main()
