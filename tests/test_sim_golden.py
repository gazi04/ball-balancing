"""Golden test of the simulation (digital twin plan T1).

The plant loop is about to be split into reusable pieces for the digital twin (T2). This
test pins the current results of `simulate` / `simulate_beam` bit-for-bit, so the camera
numbers stay reproducible (CLAUDE.md) and the refactor cannot change behaviour unnoticed.
If it fails: the sim changed. Do not regenerate the golden file to make it pass (see
tests/data/make_golden.py).
"""

from pathlib import Path

import numpy as np
import pytest

from golden_cases import CASES, run_all

GOLDEN = Path(__file__).parent / "data" / "sim_golden.npz"


@pytest.fixture(scope="module")
def golden():
    with np.load(GOLDEN) as g:
        return {k: g[k] for k in g.files}


@pytest.fixture(scope="module")
def current():
    return run_all()


def test_same_keys(golden, current):
    assert sorted(current) == sorted(golden)


@pytest.mark.parametrize("case", sorted(CASES))
def test_case_bit_identical(case, golden, current):
    keys = sorted(k for k in golden if k.startswith(case + "/"))
    assert keys, f"no golden arrays for {case}"
    for k in keys:
        assert current[k].dtype == golden[k].dtype, k
        assert current[k].shape == golden[k].shape, k
        assert np.array_equal(current[k], golden[k]), f"{k} differs from the golden run"


def test_cases_cover_the_plant_branches(current):
    """The golden data must actually exercise the branches the refactor touches."""
    beam = "beam_vectorised"
    assert current[f"{beam}/fell"].any() and not current[f"{beam}/fell"].all()  # falls / stays
    assert (current[f"{beam}/dist"] == -1).any()                               # dropouts
    d, x = current[f"{beam}/dist"], current[f"{beam}/x"]
    assert ((d > 0) & (np.abs(d - 105.0 - x) > 30)).any()                      # outlier spikes in
    assert (current[f"{beam}/flags"] & 1).any()                                # range gate fired
    assert (current[f"{beam}/flags"] & 4).any()                                # tilt clamp fired
    tilt = current["camera_pwm_tilt_limit/tilt"]
    assert np.isclose(np.abs(tilt).max(), 2.0)                                 # tilt limit hit
    assert current["camera_vectorised/x"].shape[1] == 3                        # vectorised
