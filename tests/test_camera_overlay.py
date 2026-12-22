"""The rover's view over its video (robo/console/camera_overlay.py, docs/interfaces.md section 14).

The geometry is the message's: these tests build a message with a pinhole model of THEIR OWN (the console has none) and
check that what the overlay draws and labels is what the message says, whatever the widget's size; that a message is
drawn only over the frame it describes (or a still head's, fading); and, offscreen, that the picture really changes.
"""
import os
from pathlib import Path

import pytest

import robo_v1_pb2 as pb
from robo.console import camera_overlay as co

pytestmark = pytest.mark.timeout(60)

REAL_FRAME = Path(os.environ.get("ROBO_OVERLAY_FRAME", "~/rover-data/home-marker/home-view-south-2026-12-09.jpg")).expanduser()
W, H = 648, 486
F, CAM_H, HORIZON = 632.0, 0.165, 232.0       # the test's own pinhole camera: focal px, lens height m, horizon row


def row_of(range_m: float) -> float:
    return HORIZON + F * CAM_H / range_m


def range_of(row: float) -> float:
    return F * CAM_H / (row - HORIZON)


def col_of(lateral_m: float, range_m: float) -> float:
    return W / 2 - lateral_m * F / range_m


def make_view(frame_t: float = 1000.0, pan: float = 0.0, seq: int = 1, foot_rows=None, stopping: bool = True,
              rule=pb.CAMERA_STOP_FAR, box_r: float = 0.56) -> pb.CameraView:
    """40 bands of 16 px. Floor to the wall at 1.0 m except a box on the left (0.56 m) and a hamper at the right (0.85 m);
    the two bands on the far left are unknown (nothing on the floor model there)."""
    nb, bw, x0 = 40, 16, 4
    rows, ranges, lats, states, flags = [], [], [], [], bytearray()
    for b in range(nb):
        u = x0 + b * bw + bw / 2
        if b < 2:
            states.append(pb.CAMERA_BAND_UNKNOWN), rows.append(0), ranges.append(0), lats.append(0), flags.append(0)
            continue
        if foot_rows is not None:
            r = foot_rows[b]
        elif 8 <= b <= 16:
            r = box_r
        elif 28 <= b <= 33:
            r = 0.85
        elif b >= 36:
            r = 2.0                     # the floor followed clear to the reach, 2 m
        else:
            r = 1.0
        state = pb.CAMERA_BAND_FOOT if r < 2.0 else pb.CAMERA_BAND_CLEAR
        v = row_of(r)
        lat = -(u - W / 2) * r / F
        states.append(state)
        rows.append(round(v))
        ranges.append(round(r * 1000))
        lats.append(round(lat * 1000))
        flags.append(1 if abs(lat) <= 0.16 else 0)
    ticks = [400, 500, 600, 800, 1000, 1250, 1500, 1750, 2000, 2400]
    left, right = [], []
    for t in ticks:
        left += [round(col_of(0.16, t / 1000)), round(row_of(t / 1000))]
        right += [round(col_of(-0.16, t / 1000)), round(row_of(t / 1000))]
    m = pb.CameraView(camera="mast", frame_ns=round(frame_t * 1e9), frame_seq=seq, image_width=W, image_height=H, pan_rad=pan,
                      status="used", used=True, horizon_row=HORIZON, blind_row=H, blind_range_mm=round(range_of(H) * 1000),
                      band_x0=x0, band_width=bw, bands=nb, band_state=bytes(states), band_row=rows, band_range_mm=ranges,
                      band_lateral_mm=lats, band_flags=bytes(flags), corridor_half_mm=160, corridor_range_mm=ticks,
                      corridor_left=left, corridor_right=right, lens_ahead_of_front_mm=30, floor_model="6 prototypes, exposure gain x1.00",
                      model_protos=6, exposure_gain=1.0)
    s = m.stop
    s.rule = rule
    s.stop_range_mm = 720
    s.foot = True
    s.foot_range_mm = round(box_r * 1000)
    s.foot_bearing_mrad = -262
    s.foot_band = 12
    s.foot_trusted = True
    s.foot_frames = 2
    sv = round(row_of(0.72))
    s.stop_line.extend([round(col_of(0.16, 0.72)), sv, round(col_of(-0.16, 0.72)), sv])
    if stopping:
        s.stopping = True
        s.verdict = "camera stop: nearest floor end 56 cm at bearing -15 deg, stop distance 72 cm"
    return m


# ---- geometry: all of it from the message ------------------------------------------------------------------------
def test_band_points_carry_the_messages_rows_and_ranges():
    m = make_view()
    pts = co.band_points(m)
    assert len(pts) == 40
    assert pts[0].state == co.BAND_UNKNOWN and pts[0].range_mm == 0
    b = pts[12]
    assert b.state == co.BAND_FOOT and b.range_mm == 560 and b.row == m.band_row[12]
    assert b.u0 == 4 + 12 * 16 and b.u1 == b.u0 + 16 and b.u == b.u0 + 8
    assert b.in_corridor == bool(m.band_flags[12] & 1)
    # the row is what the message says, and the range is what the message says of that row: no model in between
    assert abs(range_of(b.row) - 0.56) < 0.005


def test_floor_end_line_breaks_at_unknown_bands_and_marks_feet():
    m = make_view()
    segs = co.floor_end_segments(co.band_points(m))
    assert len(segs) == 37                                   # 38 decided bands, one line through them; bands 0 and 1 break nothing
    assert all(s[4] in (co.BAND_CLEAR, co.BAND_FOOT) for s in segs)
    edge = [s for s in segs if s[0] == 4 + 7 * 16 + 8][0]    # band 7 to band 8: 1.0 m to the 0.56 m box: a foot
    assert edge[4] == co.BAND_FOOT and edge[3] == m.band_row[8]
    # an unknown band in the middle splits the line
    m2 = make_view()
    st = bytearray(m2.band_state)
    st[20] = co.BAND_UNKNOWN
    m2.band_state = bytes(st)
    assert len(co.floor_end_segments(co.band_points(m2))) == 35


def test_corridor_ticks_take_rows_from_the_message():
    m = make_view()
    left, right = co.corridor_lines(m)
    assert len(left) == len(right) == len(m.corridor_range_mm) == 10
    assert left[0][0] < right[0][0] and right[-1][0] - left[-1][0] < right[0][0] - left[0][0]      # converging up the picture
    assert left[-1][1] < left[0][1]
    ticks = co.range_ticks(m)
    assert [t[0] for t in ticks] == [600, 1000, 1500, 2000]
    for rng, lp, rp in ticks:
        assert lp[1] == rp[1] == round(row_of(rng / 1000))     # the message's row for that range
    assert co.range_ticks(m, wanted=(1250,))[0][0] == 1250
    m.corridor_left[:] = m.corridor_left[:6]                   # a message with fewer points than ranges draws what it has
    assert [t[0] for t in co.range_ticks(m)] == [600]


def test_nearest_foot_and_labels():
    m = make_view()
    u, v, r = co.nearest_foot(m)
    assert (u, v, r) == (4 + 12 * 16 + 8, m.band_row[12], 560)
    assert co.metres(r) == "0.56 m" and co.short_metres(1500) == "1.5" and co.short_metres(600) == "0.6"
    m.stop.foot = False
    assert co.nearest_foot(m) is None
    m.stop.foot = True
    m.stop.foot_band = 99
    assert co.nearest_foot(m) is None
    assert co.line_points(m.stop.stop_line) == tuple(float(x) for x in m.stop.stop_line)
    assert co.line_points([]) is None


# ---- matching: a message is about one frame --------------------------------------------------------------------
def test_exact_match_by_exposure_time():
    st = co.CameraViewStore()
    st.add(make_view(1000.0, seq=1))
    st.add(make_view(1000.25, seq=2))
    p = st.pick(1000.26)
    assert p is not None and p.exact and p.alpha == 1.0 and p.msg.frame_seq == 2
    p = st.pick(1000.02)
    assert p.exact and p.msg.frame_seq == 1


def test_a_sweeping_head_never_gets_a_message_from_another_time():
    st = co.CameraViewStore()
    for i in range(5):
        st.add(make_view(1000.0 + 0.25 * i, pan=0.3 * i, seq=i + 1))      # 0.3 rad in 0.25 s: the head sweeps
    assert st.pick(1000.5).exact                                          # the frame itself: drawn
    assert st.pick(1000.62) is None                                       # between messages, head moving: nothing
    assert st.pick(1001.4) is None                                        # after the newest by 0.4 s


def test_a_still_head_keeps_the_overlay_a_moment_and_it_fades_out():
    st = co.CameraViewStore()
    for i in range(4):
        st.add(make_view(1000.0 + 0.25 * i, pan=0.1, seq=i + 1))
    fresh = st.pick(1000.85)                                              # 0.1 s after the newest (at 1000.75), head still
    near = st.pick(1001.0)
    old = st.pick(1001.2)                                                 # 0.45 s after it
    assert fresh is not None and not fresh.exact and 0.7 <= fresh.alpha <= 0.75
    assert near is not None and near.alpha < fresh.alpha
    assert old is not None and 0 < old.alpha < near.alpha
    assert st.pick(1001.3) is None                                        # stale more than 0.5 s: hidden


def test_stream_without_exposure_times_is_never_exact():
    st = co.CameraViewStore()
    for i in range(3):
        st.add(make_view(1000.0 + 0.25 * i, pan=0.1, seq=i + 1))
    p = st.pick(1000.5, approx=True)
    assert p is not None and not p.exact
    assert st.pick(None) is None


def test_store_is_per_frame_and_survives_a_restart():
    st = co.CameraViewStore()
    st.add(make_view(1000.0, seq=7))
    st.add(make_view(1000.0, seq=7, stopping=False))      # the stop decision's message for the same frame replaces it
    assert len(st.msgs) == 1 and not st.msgs[0].stop.stopping
    st.add(make_view(999.0, seq=6))                       # older: ignored
    assert len(st.msgs) == 1
    st.add(make_view(500.0, seq=1))                       # the robot's program began again: forget the old run
    assert len(st.msgs) == 1 and st.msgs[0].frame_seq == 1


def test_overlay_state_switch_and_camera_name():
    s = co.OverlayState(True)
    seen = []
    s.on_change(seen.append)
    assert not s.applies_to("mast")                      # nothing heard yet
    s.add(make_view())
    assert s.applies_to("mast") and not s.applies_to("overview")
    s.set_enabled(False)
    s.set_enabled(False)
    assert seen == [False] and not s.applies_to("mast")


# ---- painting, offscreen ------------------------------------------------------------------------------------------
def _frame_image():
    from PyQt6.QtGui import QColor, QImage
    if REAL_FRAME.exists():
        img = QImage(str(REAL_FRAME))
        assert not img.isNull() and (img.width(), img.height()) == (W, H)
        return img, True
    img = QImage(W, H, QImage.Format.Format_RGB32)
    img.fill(QColor("#b8b0a0"))
    return img, False


def _view(qtbot, state, w=W, h=H, exposure=1000.0, compact=False):
    from robo.console.camera import CameraView
    v = CameraView("mast")
    qtbot.addWidget(v)
    v.compact = compact
    v.image, _real = _frame_image()
    v.capture_t, v.exposure_t = exposure + 0.05, exposure
    v.overlay_state = state
    v.age_s = lambda: 0.1               # the frame's age tag would otherwise change between two grabs
    v.resize(w, h)
    return v


def _px(img, x, y):
    c = img.pixelColor(int(round(x)), int(round(y)))
    return c.red(), c.green(), c.blue()


def _region_changed(a, b, x, y, r=4):
    return any(_px(a, i, j) != _px(b, i, j) for i in range(int(x) - r, int(x) + r + 1) for j in range(int(y) - r, int(y) + r + 1))


def test_overlay_is_drawn_over_the_matching_frame_and_scales_with_the_widget(qtbot, tmp_path):
    state = co.OverlayState(True)
    m = make_view()
    state.add(m)
    shots = Path(os.environ.get("ROBO_OVERLAY_SHOTS", tmp_path))
    shots.mkdir(parents=True, exist_ok=True)
    base = _view(qtbot, co.OverlayState(True))        # no message heard: the plain video
    plain = base.grab().toImage()
    for w, h in ((W, H), (W // 2, H // 2), (1000, 750)):
        v = _view(qtbot, state, w, h)
        shot = v.grab().toImage()
        pl = base.grab().toImage() if (w, h) == (W, H) else _view(qtbot, co.OverlayState(True), w, h).grab().toImage()
        sx, sy = w / W, h / H
        # the corridor's left edge at 1.0 m (a tick the message gives), the floor-end line at a foot band, the stop line
        left, _right = co.corridor_lines(m)
        ul, vl = left[4]                                                       # 1.0 m
        assert _region_changed(shot, pl, ul * sx, vl * sy), f"corridor missing at {w}x{h}"
        b = co.band_points(m)[12]
        assert _region_changed(shot, pl, b.u * sx, b.row * sy), f"floor end missing at {w}x{h}"
        sl = co.line_points(m.stop.stop_line)
        mid = ((sl[0] + sl[2]) / 2, (sl[1] + sl[3]) / 2)
        r, g, bl = _px(shot, mid[0] * sx, mid[1] * sy)
        assert r > 180 and g < 110, f"stop line not red at {w}x{h}: {(r, g, bl)}"     # BAD red over the picture
        if (w, h) == (W, H):
            shot.save(str(shots / "camera-view-overlay.png"))
    assert plain != _view(qtbot, state).grab().toImage()
    # the same view when the rover is not stopping (the box 0.88 m away, beyond the stop line): the other picture of the docs
    free = co.OverlayState(True)
    free.add(make_view(stopping=False, box_r=0.88))
    _view(qtbot, free).grab().toImage().save(str(shots / "camera-view-overlay-free.png"))


def test_switch_off_and_stale_message_draw_nothing(qtbot):
    state = co.OverlayState(True)
    state.add(make_view(1000.0))
    on = _view(qtbot, state).grab().toImage()
    plain = _view(qtbot, co.OverlayState(True)).grab().toImage()
    assert on != plain
    state.set_enabled(False)
    assert _view(qtbot, state).grab().toImage() == plain
    state.set_enabled(True)
    stale = _view(qtbot, state, exposure=1003.0).grab().toImage()          # three seconds later: hidden
    assert stale == _view(qtbot, co.OverlayState(True), exposure=1003.0).grab().toImage()
    other = _view(qtbot, state)
    other.name = "overview"                                                # another camera of the robot: not drawn on
    bare = _view(qtbot, co.OverlayState(True))
    bare.name = "overview"
    assert other.grab().toImage() == bare.grab().toImage()


def test_inset_mirror_draws_the_overlay_from_its_source(qtbot):
    from robo.console.camera import CameraView
    state = co.OverlayState(True)
    state.add(make_view(1000.0))
    src = _view(qtbot, state)
    inset = CameraView("camera")
    qtbot.addWidget(inset)
    inset.compact = True
    inset.overlay_state = state
    inset.resize(324, 243)
    inset.mirror(src)
    plain = CameraView("mast")
    qtbot.addWidget(plain)
    plain.compact = True
    plain.resize(324, 243)
    plain.image, plain.capture_t = src.image, src.capture_t
    assert inset.grab().toImage() != plain.grab().toImage()


def test_the_map_tabs_rovers_view_box_hides_the_overlay_on_the_inset_and_follows_the_shared_switch(qtbot):
    from tests.test_console_map_viewpoint import camera_tab
    t, mast = camera_tab(qtbot)
    state = co.OverlayState(True)
    told: list[bool] = []
    state.on_change(told.append)
    t.canvas.inset.age_s = mast.age_s = lambda: 0.1        # as in _view: the age tag must not change between two grabs
    t.set_overlay_state(state)
    mast._on_exposure(1000.0)
    mast._on_frame(_frame_image()[0], 1000.05, 1000.05)
    plain = t.canvas.inset.grab().toImage()
    state.add(make_view(1000.0))
    assert t.overlay_box.isVisible() and t.overlay_box.isChecked()
    drawn = t.canvas.inset.grab().toImage()
    assert drawn != plain
    t.overlay_box.click()
    assert told == [False] and not state.enabled and t.canvas.inset.grab().toImage() == plain
    state.set_enabled(True)                                                # switched on in the Current state tab
    assert t.overlay_box.isChecked() and t.canvas.inset.grab().toImage() == drawn


def test_verdict_text_only_while_stopping(qtbot, tmp_path):
    state = co.OverlayState(True)
    state.add(make_view(stopping=True))
    stopped = _view(qtbot, state).grab().toImage()
    state2 = co.OverlayState(True)
    state2.add(make_view(stopping=False))
    free = _view(qtbot, state2).grab().toImage()
    # the verdict's box is the dark red one under the name tag, top left
    assert _region_changed(stopped, free, 60, 48, r=6)
