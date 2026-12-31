import math
from types import SimpleNamespace

import pytest
from steelhead_uwr.pool_depth import PoolDepthMeter
from steelhead_uwr.steps import Settings


# Build something that looks like a report of the DVL.
def report(altitude, beams=4, valid=True):
    return SimpleNamespace(
        altitude=altitude, num_good_beams=beams, beam_ranges_valid=valid
    )


def test_pool_depth_is_the_water_above_and_below_the_robot():
    meter = PoolDepthMeter(Settings(pool_depth=4.0))
    assert "can't hear the floor" in meter.find_problem()
    for altitude in (3.0, 3.01, 2.99, 3.0, 9.0):  # the last one is an echo
        meter.add(report(altitude), 1.5, 0.0, 0.0)
    assert meter.pool_depth == pytest.approx(4.55)
    assert meter.find_problem() is None


def test_a_leaning_robot_measures_the_same_depth():
    meter = PoolDepthMeter(Settings())
    for _ in range(5):
        meter.add(report(3.0 / math.cos(0.2)), 1.0, 0.2, 0.0)
    assert meter.pool_depth == pytest.approx(4.05)


@pytest.mark.parametrize(
    "bad", [report(3.0, beams=2), report(3.0, valid=False), report(math.nan), report(0)]
)
def test_bad_reports_do_not_count(bad):
    meter = PoolDepthMeter(Settings())
    for _ in range(10):
        meter.add(bad, 1.0, 0.0, 0.0)
    assert meter.pool_depth is None


def test_a_depth_that_makes_no_sense_is_a_problem():
    meter = PoolDepthMeter(Settings(pool_depth=4.0))
    for _ in range(5):
        meter.add(report(7.5), 0.0, 0.0, 0.0)
    assert "7.5 m deep" in meter.find_problem()
