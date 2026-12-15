"""The logger's watchdog for a link that routes nothing (robo/logger/watchdog.py, robo-control#192 Next 2): the
bookkeeping, no bus. The recorder's side, through the gap proxy's deaf link, is in tests/test_logger_catchup.py."""
from robo import record
from robo.logger import watchdog
from robo.logger.watchdog import Watchdog

ROVER, CONSOLE, OTHER = "a" * 32, "c" * 32, "e" * 32


def run(w: Watchdog, t0: float, t1: float, peers: set[str], heard: bool = False) -> list:
    """Tick once a second from t0 to t1 (excluded) with these peers, hearing the rover before each tick or not.
    Returns (time, robots found deaf) for each tick that found any; each is reset at once, as the recorder does."""
    out = []
    t = t0
    while t < t1:
        if heard:
            w.heard("rover", t - 0.5)
        deaf, _ = w.tick(t, peers)
        if deaf:
            out.append((t, [d.robot for d in deaf]))
            w.reset(deaf, t)
        t += 1.0
    return out


def test_the_bound_is_well_above_the_status_period_and_the_lease_and_inside_the_ring():
    assert watchdog.DEAF_AFTER_S >= 10 * watchdog.STATUS_PERIOD_S
    assert watchdog.DEAF_AFTER_S >= 2 * watchdog.LEASE_S
    assert watchdog.DEAF_AFTER_S + watchdog.LEASE_S < record.RING_S / 4     # the hole stays well inside the ring


def test_a_robot_still_a_peer_but_silent_for_the_bound_is_deaf_and_not_before():
    w = Watchdog()
    assert run(w, 1.0, 30.0, {ROVER, CONSOLE}, heard=True) == []
    # Nothing more of the rover's record after t = 28.5; it and the console are still listed.
    found = run(w, 30.0, 70.0, {ROVER, CONSOLE})
    assert found == [(59.0, ["rover"])]                        # 30.5 s after it was last heard
    assert w.resets == 1 and w.robots["rover"].resets == 1


def test_a_robot_that_is_gone_is_absent_and_never_reset_for():
    w = Watchdog()
    run(w, 1.0, 30.0, {ROVER, CONSOLE}, heard=True)
    # The rover's Wi-Fi goes: it stays listed until its lease runs out (10 s), the console stays.
    assert run(w, 30.0, 40.0, {ROVER, CONSOLE}) == []
    assert run(w, 40.0, 3600.0, {CONSOLE}) == []
    assert run(w, 3600.0, 3700.0, set()) == [] and w.resets == 0


def test_resets_that_do_not_help_back_off_and_hearing_the_robot_starts_over():
    w = Watchdog()
    run(w, 1.0, 30.0, {ROVER}, heard=True)
    found = [t for t, _ in run(w, 30.0, 1500.0, {ROVER})]
    gaps = [b - a for a, b in zip([28.5] + found, found)]
    assert gaps[:6] == [30.5, 60, 120, 240, 300, 300]
    assert set(round(g) for g in gaps[4:]) == {300}            # never more often than BACKOFF_MAX_S
    # Heard again: reported once, with the time since the last reset, and the next deaf spell waits 30 s again.
    w.heard("rover", 1500.5)
    deaf, back = w.tick(1501.0, {ROVER})
    assert deaf == [] and back == [("rover", 1501.0 - found[-1])] and w.robots["rover"].resets == 0
    assert w.tick(1502.0, {ROVER})[1] == []
    assert [t for t, _ in run(w, 1502.0, 1540.0, {ROVER})] == [1531.0]


def test_a_peer_that_came_and_went_while_the_robot_was_heard_is_not_one_of_its_own():
    w = Watchdog()
    run(w, 1.0, 20.0, {ROVER, OTHER}, heard=True)
    run(w, 20.0, 50.0, {ROVER}, heard=True)                    # OTHER left; the window forgets it after 20 s
    assert w.peers_of("rover") == {ROVER}
    # The rover goes; OTHER comes back. The rover's own peer is not listed: absent.
    assert run(w, 50.0, 200.0, {OTHER}) == []


def test_a_robot_heard_with_no_peer_in_common_is_never_reset_for():
    w = Watchdog()
    run(w, 1.0, 20.0, {ROVER}, heard=True)
    run(w, 20.0, 50.0, {OTHER}, heard=True)                    # a new session of it (another Zenoh id) ...
    assert w.peers_of("rover") == {OTHER}
    w2 = Watchdog()
    run(w2, 1.0, 30.0, set(), heard=True)                      # ... and one heard through a router: no peers
    assert run(w2, 30.0, 300.0, {CONSOLE}) == [] and w2.peers_of("rover") == set()


def test_a_reset_for_one_robot_does_not_count_against_another():
    w = Watchdog()
    for t in range(1, 30):
        w.heard("rover", t - 0.5)
        w.heard("biped", t - 0.5)
        w.tick(float(t), {ROVER, OTHER})
    for t in range(30, 45):                                    # the biped goes on being heard, the rover not
        w.heard("biped", t - 0.5)
        w.tick(float(t), {ROVER, OTHER})
    w.heard("biped", 44.5)
    for t in range(45, 61):
        deaf, _ = w.tick(float(t), {ROVER, OTHER})
        if deaf:
            assert [d.robot for d in deaf] == ["rover"] and t == 59
            assert "rover is still a Zenoh peer" in deaf[0].line() and "routes nothing" in deaf[0].line()
            w.reset(deaf, float(t))
    assert w.robots["rover"].resets == 1 and w.robots["biped"].resets == 0
    # Then the biped falls silent too. Its silence is reckoned from the reset (59 + 30), not from when it was last
    # heard (44.5 + 30). Each then waits 60 s for its next, counted from the latest reset of the session (89).
    found = [(t, [d.robot for d in deaf]) for t in range(61, 151) for deaf in [w.tick(float(t), {ROVER, OTHER})[0]]
             if deaf and not w.reset(deaf, float(t))]
    assert found == [(89, ["biped"]), (149, ["rover", "biped"])]
