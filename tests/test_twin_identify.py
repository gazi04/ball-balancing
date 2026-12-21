"""Parameter fit of the twin (digital twin plan T9): recovers the truth of synthetic sessions.

Criteria: ratio +-3 %, neutral +-0.3 servo deg, total lag (delay + tau) +-10 ms, friction
+-0.1 /s. Delay and tau are not separable from ball data (see twin.identify), so the lag is
checked as their sum.
"""

import json

import pytest

from ball_balancing import runlog, twin
from ball_balancing.config import DEFAULT_CONFIG
from ball_balancing.twin import excitation_script, identified_config_keys, identify, synth_session


def _cfg():
    return json.loads(json.dumps(DEFAULT_CONFIG))


def _check(res, truth):
    p = res["params"]
    lag_true = truth.get("delay_ms", 5.0) + 1000 * truth["servo_tau_s"]
    assert p["ratio"] == pytest.approx(truth["ratio"], rel=0.03), res
    assert p["neutral"] == pytest.approx(truth["neutral"], abs=0.3), res
    assert res["lag_ms"] == pytest.approx(lag_true, abs=10.0), res
    assert p["friction_per_s"] == pytest.approx(truth.get("friction_per_s", 0.0), abs=0.1), res
    assert res["cost_mm2"] < res["cost_nominal_mm2"] and not res["at_edge"]


@pytest.mark.parametrize("truth", [
    {"ratio": 0.19, "neutral": 90.0, "servo_tau_s": 0.08, "delay_ms": 15.0},
    {"ratio": 0.13, "neutral": 88.5, "servo_tau_s": 0.02},
    {"ratio": 0.15, "neutral": 92.0, "servo_tau_s": 0.03, "friction_per_s": 0.5},
], ids=["slow-servo", "low-ratio", "friction"])
def test_recovers_the_truth(tmp_path, truth):
    d = synth_session(excitation_script(), truth, _cfg(), tmp_path / "run", seed=1)
    _check(identify([d], _cfg()), truth)


def test_far_off_value_is_flagged(tmp_path):
    truth = {"ratio": 0.30, "neutral": 90.0, "servo_tau_s": 0.03}  # 2x the config: outside the grid
    d = synth_session(excitation_script(), truth, _cfg(), tmp_path / "run", seed=0)
    assert "ratio" in identify([d], _cfg(), rounds=1)["at_edge"]


def test_needs_excitation(tmp_path):
    d = synth_session([(0.5, "!place 500")], {"noise_mm": 0.0}, _cfg(), tmp_path / "run", duration=4)
    with pytest.raises(ValueError):
        identify([d], _cfg())


def test_config_keys():
    res = {"params": {"ratio": 0.17123, "neutral": 91.234, "delay_ms": 12.0, "servo_tau_s": 0.0512,
                      "friction_per_s": 0.0}, "fit_delay": False}
    keys = identified_config_keys(res)
    assert keys == {"beam.linkage_ratio": 0.1712, "beam.neutral_deg": 91.2,
                    "beam.sim.servo_tau_s": 0.051, "beam.sim.friction_per_s": 0.0}
    assert identified_config_keys({**res, "fit_delay": True})["beam.sim.delay_ms"] == 12.0


def test_cli_save_writes_only_the_identified_keys(tmp_path, monkeypatch, capsys):
    from ball_balancing import config

    logs = tmp_path / "logs"
    logs.mkdir()
    truth = {"ratio": 0.17, "neutral": 91.0, "servo_tau_s": 0.05}
    synth_session(excitation_script(), truth, _cfg(), logs / "20261220-120000_synth-beam", seed=2)
    conf = tmp_path / "config.json"
    conf.write_text(json.dumps({"serial_port": "/dev/ttyUSB0", "beam": {"d_center_mm": 105.0}}))
    monkeypatch.setattr(runlog, "LOGS_DIR", logs)
    monkeypatch.setattr(config, "CONFIG_PATH", conf)
    monkeypatch.setattr(twin, "load_config", lambda: _cfg())
    twin.main(["identify", "latest", "--save"])
    saved = json.loads(conf.read_text())
    assert saved["serial_port"] == "/dev/ttyUSB0" and saved["beam"]["d_center_mm"] == 105.0
    assert saved["beam"]["linkage_ratio"] == pytest.approx(0.17, rel=0.03)
    assert set(saved["beam"]["sim"]) == {"servo_tau_s", "friction_per_s"}  # delay kept
    out = list(logs.glob("*_twin-identify/result.json"))
    assert len(out) == 1 and "config_keys" in json.loads(out[0].read_text())
    assert "Wrote" in capsys.readouterr().out
