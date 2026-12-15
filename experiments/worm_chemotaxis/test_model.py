"""Checks of the model against PROTOCOL.md.  Run: python3 -m pytest experiments/worm_chemotaxis"""
import numpy as np
import pytest

import model


def test_basal_pirouette_rate_matches_the_responsive_fit_at_zero():
    assert model.pirouette_rate(np.array(0.0)) == pytest.approx(model.BASAL_PIROUETTE, abs=1e-4)


def test_analytic_gradient_matches_finite_differences():
    pos = np.array([[0.0, 0.0], [10.0, 7.0], [30.0, -5.0]])
    step = 1e-5
    _, grad = model.salt(pos, 0.0)
    for axis in (0, 1):
        shift = np.zeros(2)
        shift[axis] = step
        numeric = (model.salt(pos + shift, 0.0)[0] - model.salt(pos - shift, 0.0)[0]) / (2 * step)
        assert grad[:, axis] == pytest.approx(numeric, rel=1e-5)


@pytest.mark.parametrize("valence", [1, -1])
def test_weathervane_alone_steers_in_the_right_direction(monkeypatch, valence):
    monkeypatch.setattr(model, "CURVE_SD", 0.0)
    monkeypatch.setattr(model, "BASAL_PIROUETTE", 0.0)
    cond = model.Condition(pirouette=False, weathervane=True, valence=valence)
    result = model.simulate(cond, seed=1)
    assert result["progress"] * valence > 0.0


def test_a_plate_is_reproducible():
    cond = model.Condition(force=0.003, alpha=0.5)
    first = model.simulate(cond, seed=5, steps=300)
    assert model.simulate(cond, seed=5, steps=300) == first
