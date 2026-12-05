"""The wander's reading of a sweep when the range sensor's beam is wide (robo-control#102), without the
simulator: the twin's room is rebuilt here from boxes and the readings are cast by hand, so the reasoning
is pinned in a fraction of a second instead of a two-minute run (tests/test_wander_sim.py has that).

The rover repo's twin read one ray along the pan until rover-bot#53, which gave it the beam measured on the
real sensor (docs/2026-12-04-slam-measurements.md there): 30 degrees to each side of an axis 8 degrees left
of the pan's. In the corner the simulated runs start from, that beam reads the walls at 30 cm over the
whole sweep, and in the lane out of it (a wall 50 cm off on one side, a crate 55 cm off on the other) it
reads about a metre however long the lane is, because its edges meet the wall and the crate.
"""
import math

import pytest

from robo.autonomy import wander as wd
from robo.testing.room import Box

WIDE = (30.0, 8.0)       # the measured beam: half-width, axis offset from the pan (degrees, positive left)
RAY = (0.0, 0.0)         # what the twin had before: one ray along the pan
SENSOR_AHEAD = 0.135     # the sensor's distance ahead of the body's centre in the twin, m

# The twin's room as far as the sensor sees it: four walls (inner faces at +-2.5 m) and the crate at the
# north-west that is as tall as the sensor.
ROOM = [Box("wall_e", 2.55, 0.0, 0.05, 2.6, 0.0, 0.6), Box("wall_w", -2.55, 0.0, 0.05, 2.6, 0.0, 0.6),
        Box("wall_n", 0.0, 2.55, 2.6, 0.05, 0.0, 0.6), Box("wall_s", 0.0, -2.55, 2.6, 0.05, 0.0, 0.6),
        Box("crate1", -1.2, 1.4, 0.2, 0.2, 0.0, 0.3)]


def reading(x: float, y: float, yaw: float, pan: float, beam: tuple[float, float]) -> float:
    """What the twin's sensor reads (cm): the nearest hit of a fan of rays one degree apart across the beam."""
    half, axis = beam
    ox, oy = x + SENSOR_AHEAD * math.cos(math.radians(yaw)), y + SENSOR_AHEAD * math.sin(math.radians(yaw))
    n = round(half)
    best = 400.0
    for i in range(-n, n + 1):
        a = math.radians(yaw + pan + axis + (i * half / n if n else 0.0))
        for b in ROOM:
            t = b.ray(ox, oy, math.cos(a), math.sin(a))
            if t is not None:
                best = min(best, 100 * t)
    return float(round(best))


def sweep(pose: tuple[float, float, float], beam: tuple[float, float], w: wd.Wander) -> list[tuple[float, float]]:
    return [(a, reading(*pose, a, beam)) for a in w.scan_angles(None)]


def make(beam: tuple[float, float]) -> wd.Wander:
    w = wd.Wander(wd.WanderConfig(beam_half_deg=beam[0], beam_axis_deg=beam[1]))
    w.attach((-70.0, 70.0))
    return w


# nose into the north-west corner, walls 0.4 m away (the test's "corner" start), and after the back-off
CORNER = (-2.1, 2.1, 135.0)
# in the lane south of the corner, between the west wall (0.5 m) and the crate (0.6 m), facing south-ish
LANE = (-2.0, 1.6, -80.0)


@pytest.mark.parametrize("beam", [RAY, WIDE], ids=["one ray", "measured beam"])
def test_nose_into_the_corner_nothing_is_open(beam):
    w = make(beam)
    results = sweep(CORNER, beam, w)
    assert max(r for _, r in results) < 45, results            # walls 30 cm off in every direction scanned
    assert w.choose(results) is None


def test_the_wide_beam_reads_the_corner_as_one_short_range_everywhere():
    """What the sweep reads, pan by pan: 29 to 31 cm from -70 to +70 degrees, because every cone holds a
    wall's near foot. The ray read the same walls at 35 to 80 cm at the far ends."""
    w = make(WIDE)
    wide = [r for _, r in sweep(CORNER, WIDE, w)]
    ray = [r for _, r in sweep(CORNER, RAY, w)]
    assert max(wide) - min(wide) <= 2
    assert max(ray) > 40


def test_a_short_reading_does_not_condemn_the_centre_of_its_cone():
    """Beams at 0 and 24 degrees overlap: the farther reading clears the part of the nearer one's cone it
    covers, so the heading at the nearer one's centre is open when only its far edge holds the wall."""
    w = make(WIDE)
    cleared = dict(w.cleared([(0.0, 60.0), (23.3, 300.0)]))
    half, axis = WIDE
    assert cleared[round(axis)] == 300.0                 # the axis of the short reading, covered by the far one
    assert cleared[round(axis - half)] == 60.0           # the cone's far side on the other side: only the short one
    assert cleared[round(23.3 + axis + half)] == 300.0
    assert round(axis - half - 1) not in cleared          # no reading says anything out there


def test_in_the_lane_the_ray_assumption_condemns_what_the_cone_reasoning_opens():
    """The same readings, two readings of them. Fed to a wander that takes each as a ray at its pan, the
    lane out of the corner is closed (the 70 cm the cone reads at the wall's side is a return in the
    corridor); the cone-aware one knows the neighbouring beam saw past it and drives straight on."""
    cone, ray = make(WIDE), make(RAY)
    results = sweep(LANE, WIDE, cone)
    assert [r for a, r in results if a == 0.0][0] > 150
    assert ray.choose(results) is None
    best = cone.choose(results)
    assert best is not None and best[0] == 0.0 and best[1] > 150


def test_the_narrow_twin_reads_the_same_lane_open_to_the_ray_wander():
    ray = make(RAY)
    best = ray.choose(sweep(LANE, RAY, ray))
    assert best is not None and abs(best[0]) <= 24


def test_the_distances_the_beam_allows():
    """A wall 45 cm off the centre line reads at most 45 / sin(30 deg) = 90 cm to a 30 degree beam, so the
    stop and clear distances (110, 150) are cut to that for it; a ray, and a beam of 15 degrees, change
    nothing."""
    assert make(WIDE).cfg.stop_cm == pytest.approx(90.0)
    assert make(WIDE).cfg.clear_cm == pytest.approx(90.0)
    assert make(WIDE).cfg.corridor_cm == 30.0
    for beam in (RAY, (15.0, 0.0)):
        w = make(beam)
        assert (w.cfg.stop_cm, w.cfg.clear_cm, w.cfg.backstop_cm) == (110.0, 150.0, 95.0)


def test_the_beam_comes_from_the_options_then_the_description_then_the_measurement():
    w = wd.Wander()
    assert w.beam == (wd.BEAM_HALF_DEG, wd.BEAM_AXIS_DEG) == WIDE
    w.attach_description({"range_beam_half_deg": 15, "range_beam_axis_deg": -3})
    assert w.beam == (15.0, -3.0)
    assert w.cfg.stop_cm == 110.0
    w.attach_description({})                                  # a description that says nothing: the measurement
    assert w.beam == WIDE
    w = wd.Wander(wd.WanderConfig(beam_half_deg=0.0))         # an option wins, and only for what it names
    w.attach_description({"range_beam_half_deg": 15, "range_beam_axis_deg": -3})
    assert w.beam == (0.0, -3.0)


def test_a_short_reading_far_off_the_heading_is_the_wall_beside_not_something_ahead():
    """Cruising 40 cm off a wall the cone reads 80 cm at most, and the sweep's end beams show it at 15 to 20
    degrees off the heading: that must not stop the rover, which is what kept the corner start in place
    (robo-control#102). The same 80 cm straight ahead stops it, as the firmware's slow zone starts there."""
    w = make(WIDE)
    stop = w.cfg.stop_cm
    assert w.blocking(0.0, 85.0) < stop                    # straight ahead: stop
    assert w.blocking(-19.0, 88.0) >= stop                  # 19 degrees off, a wall 40 cm off reads this
    assert w.blocking(-19.0, 70.0) < stop                   # nearer than a wall that far off can read: stop
    assert make(RAY).blocking(-19.0, 88.0) < make(RAY).cfg.stop_cm   # a ray has no such wall at its edge


def test_a_return_near_the_heading_is_never_relieved():
    w = make(WIDE)
    assert w.blocking(0.0, 89.0) < w.cfg.stop_cm
    assert w.blocking(-4.0, 89.0) < w.cfg.stop_cm
