from pathlib import Path
from types import SimpleNamespace

import pytest

from pythrust.io import read_uiuc_performance


@pytest.fixture
def apc_uiuc(monkeypatch):
    # The validation scripts are outside the installed pythrust package.
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "validation"))
    import apc_uiuc

    return apc_uiuc


def test_cruise_uses_each_propellers_equilibrium_speed(tmp_path, apc_uiuc):
    static = tmp_path / "static.txt"
    static.write_text("RPM CT CP\n4000 0.1 0.04\n6000 0.1 0.04\n")
    forward = tmp_path / "run_6000.txt"
    forward.write_text("J CT CP eta\n0.3 0.08 0.04 0.6\n0.6 0.04 0.03 0.8\n")
    entry = {"static": [str(static)], "forward": [str(forward)]}
    model = read_uiuc_performance(0.28, static, [forward])

    points = apc_uiuc.operating_points(entry, {"model": model}, 0.254)

    cruise = points["cruise"]["model"]
    assert cruise["rpm"] != pytest.approx(0.0)
    assert cruise["advance_ratio"] == pytest.approx(0.3, abs=1e-9)
    assert cruise["reference_advance_ratio"] == pytest.approx(0.3, abs=1e-9)
    assert points["static"]["model"]["advance_ratio"] == 0.0


@pytest.mark.parametrize("power", [-0.01, 0.0])
def test_nonpositive_power_counts_in_coefficient_errors_only(tmp_path, monkeypatch, power, apc_uiuc):
    static = tmp_path / "static.txt"
    static.write_text("RPM CT CP\n5000 0.1 0.04\n")
    forward = tmp_path / "run_5000.txt"
    forward.write_text("J CT CP eta\n0.3 0.08 0.04 0.6\n0.9 0.02 0.04 0.45\n")
    entry = dict(key="fixture", family="apce", diameter_in=10, pitch_in=5,
                 static=[str(static)], forward=[str(forward)])
    model = SimpleNamespace(get_coefficients=lambda rpm, j: (0.08, 0.04) if 0 < j < 0.5 else (-0.01, power))
    monkeypatch.setattr(apc_uiuc, "models", lambda entry: {"nf7": model})
    monkeypatch.setattr(apc_uiuc, "operating_points", lambda *args: {})

    errors = apc_uiuc.evaluate(entry)["models"]["nf7"]

    assert errors["static_ct"] == pytest.approx([-1.1])
    assert errors["static_cp"] == pytest.approx([power / 0.04 - 1])
    assert errors["forward_ct"] == pytest.approx([0.0, -1.5])
    assert errors["forward_cp"] == pytest.approx([0.0, power / 0.04 - 1])
    assert errors["forward_eta"] == pytest.approx([0.0])
    assert errors["eta_max"] == pytest.approx([0.0])
