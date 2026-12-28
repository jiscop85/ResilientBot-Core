import numpy as np
import pytest
from resilientbot.learning import GROUPS, Detector, expand
from resilientbot.statistics import holm, mcnemar, median_ratio, wilson


def trial(rng, group, n=300, onset=3.0):
    t = 0.02 * np.arange(n)
    x = rng.normal(0, 0.1, (n, 5))
    if group:
        x[t >= onset, group] += 3
    return {"x": expand(x), "label": np.where(t >= onset, group, 0), "t": t, "onset": onset if group else None, "failed_at": None, "scenario": "s", "seed": 0}


def test_the_detector_learns_and_survives_saving(tmp_path):
    rng = np.random.default_rng(0)
    d = Detector.train([trial(rng, g) for g in [0, 1, 2, 3, 4] * 4])
    d.save(tmp_path / "d.json")
    d = Detector.read(tmp_path / "d.json")
    for g in range(5):
        j = d.judge(trial(rng, g))
        assert not j["false_alarm"]
        assert (j["delay"] is None) if g == 0 else (j["group"] == GROUPS[g] and j["delay"] < 0.1)


def test_inputs_never_look_into_the_future():
    x = np.random.default_rng(1).normal(size=(50, 4))
    y = x.copy()
    y[30:] += 5
    assert np.array_equal(expand(x)[:30], expand(y)[:30])


def test_statistics_against_known_values():
    assert wilson(30, 40) == pytest.approx((0.598, 0.858), abs=1e-3)
    assert mcnemar([1] * 8 + [0, 1], [0] * 8 + [0, 1]) == pytest.approx(2 / 2**8)
    assert mcnemar([1, 0], [0, 1]) == 1.0
    assert holm([0.01, 0.04, 0.03]) == pytest.approx([0.03, 0.06, 0.06])
    middle, low, high = median_ratio([1, 2, 4, 1, 2], [2, 4, 8, 2, 4])
    assert middle == pytest.approx(2) and low == pytest.approx(2) and high == pytest.approx(2)
