"""The time-of-flight range sensor in the console (robo/console/tof.py, docs/console.md "The range sensor's zones").

The frames are records of kind 19 in `rec/events` (docs/interfaces.md section 15). These tests build them byte by byte
as rover-bot's `pi/slam/tof_record.hpp` writes them, and check the decoding, the store's staleness and rate, where a
zone falls in the picture and on the map, and, offscreen, that the three views really draw it. Every picture here is
a flat colour: no camera frame is opened.
"""
import math
import os
import struct

import pytest

import robo_v1_pb2 as pb
from robo import bus
from robo.console import tof

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytestmark = pytest.mark.timeout(60)

W, H = 648, 486
# The rover's head by design (rover-bot docs/pan-head.md): the description would say this
GEOM = {"mast_x_m": 0.08, "pan_zero_deg": 0, "pan_positive": "left", "mast_fov_deg": 54.0, "mast_lens_x_m": 0.027,
        "tof_fov_deg": 45.0, "tof_x_m": 0.0232, "tof_y_m": 0.0208, "tof_height_m": 0.1185}
ZONE = math.radians(45.0 / 8)


def frame(boot_ns=1_000_000_000, side=8, default_mm=2000, zones=None, status=None) -> tof.TofFrame:
    """Every zone a valid `default_mm`, except `zones` {(row, col): mm} and `status` {(row, col): code}; a zone given
    range 0 or status 255 is "no target", any status but 5 and 9 is not vouched for."""
    n = side * side
    rng, st = [default_mm] * n, [5] * n
    for (r, c), mm in (zones or {}).items():
        rng[r * side + c] = mm
    for (r, c), code in (status or {}).items():
        st[r * side + c] = code
    for k in range(n):
        if rng[k] == 0:
            st[k] = 255
        if st[k] == 255:
            rng[k] = 0
    valid = bytes(1 if s in (5, 9) else 0 for s in st)
    return tof.TofFrame(boot_ns, side, tuple(rng), tuple([7] * n), bytes(st), valid)


def events(*frames, extra=b"", fmt=tof.EVENTS_FORMAT) -> pb.RecordEvents:
    imu = tof.REC_HEAD.pack(5, 16, 0, 20) + bytes(20)           # an IMU report between them, as the record has
    data = b"".join(imu + tof.record(f) for f in frames) + extra
    return pb.RecordEvents(format=fmt, count=2 * len(frames), records=data)


class Clock:
    def __init__(self, t=100.0):
        self.t = t

    def __call__(self):
        return self.t


# ---- decoding ------------------------------------------------------------------------------------------------------
def test_a_frame_is_decoded_from_the_bytes_the_rover_records():
    n = 64
    ranges, sigmas = list(range(100, 100 + n)), list(range(1, 1 + n))
    status, valid = bytes([5] * 60 + [255, 9, 6, 13]), bytes([1] * 60 + [0, 1, 0, 0])
    payload = bytes([8, 0, 0, 0, 0, 0, 0, 0]) + struct.pack("<64H", *ranges) + struct.pack("<64H", *sigmas) + status + valid
    assert len(payload) == 392                                    # tof_record.hpp: 8 + 64 * 6
    f = tof.decode_frame(123456789, payload)
    assert f.boot_ns == 123456789 and f.side == 8 and list(f.range_mm) == ranges and list(f.sigma_mm) == sigmas
    assert f.status == status and f.valid == valid and f.ok(0) and not f.ok(60) and f.ok(61) and not f.ok(62)
    assert tof.encode_frame(f) == payload
    four = frame(side=4)
    assert len(tof.encode_frame(four)) == 104 and tof.decode_frame(four.boot_ns, tof.encode_frame(four)) == four


def test_a_payload_of_the_wrong_size_or_side_is_refused():
    good = tof.encode_frame(frame())
    assert tof.decode_frame(1, good[:-1]) is None and tof.decode_frame(1, good + b"\0") is None
    assert tof.decode_frame(1, bytes([5]) + good[1:]) is None and tof.decode_frame(1, b"") is None


def test_frames_are_picked_out_of_a_batch_of_the_runs_record():
    a, b = frame(1000), frame(2000, zones={(0, 0): 345})
    assert tof.frames_in(events(a, b)) == [a, b]
    assert tof.frames_in(events(a, b, fmt="biped-events-1")) == []                # another robot's format: not read
    cut = events(a, extra=tof.record(b)[:-10])                                    # a batch cut short: what came before it
    assert tof.frames_in(cut) == [a]
    assert tof.frames_in(pb.RecordEvents(format=tof.EVENTS_FORMAT)) == []


def test_the_records_topic(monkeypatch):
    monkeypatch.setenv("ROBO_NS", "t42")
    assert bus.rec_events_key("rover") == "t42/robot/rover/rec/events"
    assert bus.message_type(bus.rec_events_key("rover")) is pb.RecordEvents


# ---- the store: staleness, rate, the status line -------------------------------------------------------------------
def test_a_frame_is_fresh_for_a_moment_and_then_stale():
    clock = Clock()
    s = tof.TofStore(clock)
    assert s.fresh() is None and s.status() == tof.TofStatus() and tof.status_line(s.status()) == ("no frames heard", "muted")
    f = frame()
    s.add(f)
    clock.t += tof.STALE_S - 0.01
    assert s.fresh() is f and s.status().fresh
    clock.t += 0.02
    assert s.fresh() is None
    st = s.status()
    assert st.heard and not st.fresh and st.age_s == pytest.approx(tof.STALE_S + 0.01)
    clock.t += 3.0
    text, how = tof.status_line(s.status())
    assert how == "bad" and text == "STALE: the last frame came 3.6 s ago"


def test_the_rate_is_the_robots_own_however_the_batches_arrive():
    clock = Clock()
    s = tof.TofStore(clock)
    period = 1e9 / 15
    s.add_events(events(*[frame(int(k * period)) for k in range(20)]))            # twenty frames at 15 Hz in one batch
    assert s.rate_hz() == pytest.approx(15.0, abs=0.01)
    s5 = tof.TofStore(clock)
    for k in range(30):                                                           # 5 Hz, one frame a batch
        s5.add_events(events(frame(int(k * 0.2e9))))
    assert s5.rate_hz() == pytest.approx(5.0, abs=0.01) and s5.count == 30
    one = tof.TofStore(clock)
    one.add(frame())
    assert one.rate_hz() == 0.0 and "rate not known yet" in tof.status_line(one.status())[0]


def test_a_restart_of_the_robot_forgets_the_old_frames():
    s = tof.TofStore(Clock())
    for k in range(5):
        s.add(frame(10_000_000_000 + k * 100_000_000))
    s.add(frame(5_000_000))                                                       # the boot clock began again
    assert len(s.frames) == 1 and s.rate_hz() == 0.0 and s.count == 6


def test_the_status_counts_zones_and_names_the_nearest():
    s = tof.TofStore(Clock())
    for k in range(4):
        s.add(frame(k * 100_000_000, zones={(3, 3): 560, (0, 0): 0, (0, 1): 0, (4, 4): 120},
                    status={(7, 7): 13, (4, 4): 6}))                              # the 0.12 m zone is not vouched for
    st = s.status()
    assert (st.side, st.zones, st.valid, st.nearest_mm, st.no_target, st.not_vouched) == (8, 64, 60, 560, 2, 2)
    assert st.rate_hz == pytest.approx(10.0)
    text, how = tof.status_line(st)
    assert how == "ok"
    assert text == "8x8  ·  10.0 Hz  ·  nearest 0.56 m  ·  60 of 64 zones valid  ·  2 no target, 2 not vouched for"
    blind = tof.TofStore(Clock())
    blind.add(frame(default_mm=0))
    text, how = tof.status_line(blind.status())
    assert how == "warn" and "no range in any zone" in text and "0 of 64 zones valid" in text and "64 no target" in text


# ---- geometry: the mount and the lens ------------------------------------------------------------------------------
def test_the_mount_is_the_descriptions_and_says_what_it_assumes():
    m = tof.mount_from(GEOM)
    assert (m.fov_deg, m.x_m, m.y_m, m.lens_x_m, m.mast_x_m, m.height_m) == (45.0, 0.0232, 0.0208, 0.027, 0.08, 0.1185)
    assert m.described and m.assumed == () and m.camera == "mast"
    bare = tof.mount_from({"mast_x_m": 0.08})
    assert not bare.described and bare.fov_deg == 45.0 and (bare.x_m, bare.y_m) == (0.0, 0.0) and bare.height_m is None
    assert bare.assumed == ("a field of 45 degrees", "the sensor at the lens", "no height: only level and rising zones are placed")
    cam = pb.CameraModel(width=648, height=486, fx=632, fy=632, cx=324, cy=243, mount_height_m=0.114)
    from_keyframe = tof.mount_from({"mast_lens_x_m": 0.027}, cam)
    assert from_keyframe.height_m == pytest.approx(0.114) and from_keyframe.x_m == 0.027          # at the lens
    assert "the sensor at the camera's height" in from_keyframe.assumed
    assert tof.mount_from({"tof_camera": "head"}).camera == "head"


def test_the_lens_is_the_keyframes_then_the_descriptions_then_the_default():
    cam = pb.CameraModel(width=648, height=486, fx=632, fy=630, cx=320, cy=250)
    k = tof.lens_from(cam, GEOM, W / H)
    assert (k.fx, k.fy, k.cx, k.cy) == pytest.approx((632 / 648, 630 / 486, 320 / 648, 250 / 486)) and "keyframe" in k.source
    d = tof.lens_from(None, {"mast_fov_deg": 60}, 4 / 3)
    assert d.fx == pytest.approx(0.5 / math.tan(math.radians(30))) and d.fy == pytest.approx(d.fx * 4 / 3)
    assert (d.cx, d.cy) == (0.5, 0.5) and d.source == "the description's mast_fov_deg"
    assert "default" in tof.lens_from(None, {}, 4 / 3).source
    assert tof.lens_from(pb.CameraModel(), {}, 4 / 3).fx == pytest.approx(0.5 / math.tan(math.radians(27)))


def test_zone_directions_row_0_is_up_and_column_0_is_left():
    az, el = tof.zone_angles(8, 45.0, 0, 0)
    assert az == pytest.approx(3.5 * ZONE) and el == pytest.approx(3.5 * ZONE)
    az, el = tof.zone_angles(8, 45.0, 7, 7)
    assert az == pytest.approx(-3.5 * ZONE) and el == pytest.approx(-3.5 * ZONE)
    assert tof.zone_angles(8, 45.0, 3.5, 3.5) == pytest.approx((0.0, 0.0))
    assert tof.zone_angles(4, 45.0, 0, 3) == pytest.approx((-1.5 * math.radians(11.25), 1.5 * math.radians(11.25)))
    x, y, z = tof.ray(*tof.zone_angles(8, 45.0, 0, 0))
    assert x > 0 and y > 0 and z > 0 and math.hypot(x, y, z) == pytest.approx(1.0)


# ---- geometry: in the picture --------------------------------------------------------------------------------------
def test_a_far_point_on_the_axis_is_at_the_pictures_middle_and_a_near_one_shifts_by_the_offset():
    lens = tof.lens_from(None, GEOM, W / H)
    at_lens = tof.mount_from({})
    assert tof.project(lens, at_lens, 0.0, 0.0, 1.0) == pytest.approx((0.5, 0.5))
    m = tof.mount_from(GEOM)
    f_px = lens.fx * W
    for r in (0.3, 1.0, 4.0):
        u, v = tof.project(lens, m, 0.0, 0.0, r)
        ahead = r + 0.0232 - 0.027                              # the sensor's face is 3.8 mm behind the lens
        assert v == pytest.approx(0.5)                          # the same height: no shift up or down
        assert (0.5 - u) * W == pytest.approx(f_px * 0.0208 / ahead)       # 20.8 mm to the left: left in the picture
    near, far = tof.project(lens, m, 0.0, 0.0, 0.3)[0], tof.project(lens, m, 0.0, 0.0, 4.0)[0]
    assert (0.5 - near) * W == pytest.approx(44.7, abs=0.5) and (0.5 - far) * W == pytest.approx(3.3, abs=0.2)
    assert tof.project(lens, m, 0.0, 0.0, 0.003) is None        # not ahead of the lens


def test_zones_fall_where_a_pinhole_puts_them():
    lens, m = tof.lens_from(None, GEOM, W / H), tof.mount_from({})          # the sensor at the lens: angles only
    f = frame()
    quad = tof.zone_quad(lens, m, f, 3, 4)                      # just right of and above the middle
    (u0, v0), (u1, v1), (u2, v2), (u3, v3) = quad
    assert u0 == pytest.approx(0.5) and u3 == pytest.approx(0.5) and v2 == pytest.approx(0.5) and v3 == pytest.approx(0.5)
    assert (u1 - 0.5) * W == pytest.approx(lens.fx * W * math.tan(ZONE), rel=0.01) and v0 < 0.5 and u1 > 0.5
    # the 45 degree field is narrower than the 54 degree picture and taller than it
    left, right = tof.zone_quad(lens, m, f, 3, 0)[0][0], tof.zone_quad(lens, m, f, 3, 7)[1][0]
    assert 0.0 < left < 0.15 and 0.85 < right < 1.0 and left == pytest.approx(1 - right)
    top, bottom = tof.zone_quad(lens, m, f, 0, 3)[0][1], tof.zone_quad(lens, m, f, 7, 3)[2][1]
    assert top < 0.0 and bottom > 1.0


def test_a_zone_without_a_range_is_drawn_at_the_sensors_reach():
    f = frame(zones={(3, 3): 300, (3, 4): 0}, status={(4, 4): 13})
    assert tof.zone_range_m(f, 3 * 8 + 3) == 0.3
    assert tof.zone_range_m(f, 3 * 8 + 4) == tof.FAR_M and tof.zone_range_m(f, 4 * 8 + 4) == tof.FAR_M
    lens, m = tof.lens_from(None, GEOM, W / H), tof.mount_from(GEOM)
    near, far = tof.zone_quad(lens, m, f, 3, 3), tof.zone_quad(lens, m, frame(), 3, 3)
    assert near[0][0] < far[0][0]                               # the near zone is drawn further left: the sensor is left of the lens


def test_range_colours_run_from_red_to_blue():
    assert tof.range_colour(0) == tof.range_colour(200) == "#ff4d4d" and tof.range_colour(700) == "#ffb020"
    assert tof.range_colour(1500) == "#4ade80" and tof.range_colour(3000) == tof.range_colour(9000) == "#5ad1ff"
    assert tof.range_colour(450) not in ("#ff4d4d", "#ffb020")
    assert tof.range_label(560) == "0.56" and tof.range_label(1234) == "1.2"


# ---- geometry: on the map ------------------------------------------------------------------------------------------
def floor_mm(row: int, height=0.1185) -> int:
    """The slant range at which a falling row meets the floor."""
    _, el = tof.zone_angles(8, 45.0, row, 0)
    return round(1000 * height / -math.sin(el))


def open_floor() -> dict:
    """Nothing above the floor within reach (the level and rising rows see no target) and the floor in the falling rows."""
    zones = {(r, c): 0 for r in range(4) for c in range(8)}
    zones.update({(r, c): floor_mm(r) for r in range(4, 8) for c in range(8)})
    return zones


def test_a_return_is_standing_floor_or_a_drop_by_its_height():
    m = tof.mount_from(GEOM)
    _, down = tof.zone_angles(8, 45.0, 6, 0)                    # 14 degrees down: the floor is 0.49 m away along the ray
    r = floor_mm(6) / 1000
    assert tof.zone_kind(m, down, r) == tof.FLOOR and tof.zone_kind(m, down, r + 0.02) == tof.FLOOR
    assert tof.zone_kind(m, down, 0.25) == tof.STANDING and tof.zone_kind(m, down, 0.9) == tof.DROP
    _, up = tof.zone_angles(8, 45.0, 2, 0)
    assert tof.zone_kind(m, up, 3.0) == tof.STANDING
    blind = tof.mount_from({})                                  # no height known: only what cannot be floor is placed
    assert tof.zone_kind(blind, up, 3.0) == tof.STANDING and tof.zone_kind(blind, down, r) is None


def test_the_fan_starts_at_the_sensor_and_ends_at_what_stands_there():
    m = tof.mount_from(GEOM)
    zones = open_floor()
    zones.update({(3, 3): 1000, (3, 4): 1000, (2, 0): 600})     # a wall straight ahead at 1 m, a thing at the left edge
    fan = tof.map_fan(frame(zones=zones), 2.0, 1.0, math.pi / 2, 0.0, m)        # the rover at (2, 1) facing +y
    assert fan.x == pytest.approx(2.0 - 0.0208) and fan.y == pytest.approx(1.0 + 0.08 + 0.0232)   # left of +y is -x
    assert fan.yaw == pytest.approx(math.pi / 2) and fan.half_angle == pytest.approx(math.radians(22.5))
    assert [r.kind for r in fan.rays] == [tof.STANDING, tof.FLOOR, tof.FLOOR, tof.STANDING, tof.STANDING, tof.FLOOR,
                                          tof.FLOOR, tof.FLOOR]
    mid = fan.rays[3]
    el = 0.5 * ZONE
    assert mid.dist_m == pytest.approx(math.cos(el)) and mid.yaw == pytest.approx(math.pi / 2 + 0.5 * ZONE)
    assert (mid.x, mid.y) == pytest.approx((fan.x + math.cos(mid.yaw) * mid.dist_m, fan.y + math.sin(mid.yaw) * mid.dist_m))
    assert mid.y == pytest.approx(fan.y + 1.0, abs=0.01)
    assert fan.rays[0].yaw > fan.rays[7].yaw and fan.rays[0].x < fan.x < fan.rays[7].x        # column 0 is the left one
    assert fan.nearest_standing_m() == pytest.approx(0.6 * math.cos(1.5 * ZONE))
    floor_only = fan.rays[1]
    assert floor_only.dist_m == pytest.approx(0.1185 / math.tan(0.5 * ZONE), rel=0.01)        # as far as the floor was seen


def test_the_fan_turns_with_the_pan_and_marks_a_drop():
    m = tof.mount_from(GEOM)
    zones = open_floor()
    zones.update({(7, c): 900 for c in range(8)})               # the lowest row sees past where the floor should be: a step down
    fan = tof.map_fan(frame(zones=zones), 0.0, 0.0, 0.0, math.radians(90), m)   # head turned left
    assert fan.yaw == pytest.approx(math.pi / 2)
    assert fan.x == pytest.approx(0.08 - 0.0208) and fan.y == pytest.approx(0.0232)
    assert all(r.kind == tof.DROP for r in fan.rays) and fan.nearest_standing_m() is None
    nothing = tof.map_fan(frame(default_mm=0), 0, 0, 0, 0, m)
    assert all(r.kind == tof.NOTHING and r.dist_m == 0 for r in nothing.rays)
    no_height = tof.map_fan(frame(zones=open_floor()), 0, 0, 0, 0, tof.mount_from({}))
    assert all(r.kind == tof.NOTHING for r in no_height.rays)   # the floor rows are not placed without a height


# ---- one switch ----------------------------------------------------------------------------------------------------
def test_the_state_switch_the_camera_and_who_has_the_sensor():
    clock = Clock()
    s = tof.TofState(GEOM, True, clock)
    seen, heard = [], []
    s.on_change(seen.append)
    s.on_frames(lambda: heard.append(1))
    assert not s.present(), "the description's keys alone do not say the sensor is installed"
    assert s.applies_to("mast") and not s.applies_to("overview")
    s.set_enabled(False)
    s.set_enabled(False)
    assert seen == [False] and not s.applies_to("mast")
    s.add_events(events(frame()))
    s.add_events(pb.RecordEvents(format=tof.EVENTS_FORMAT))     # a batch with no frame in it: nobody is told
    assert heard == [1] and s.present() and s.fan(0, 0, 0, 0) is None      # switched off: nothing on the map
    s.set_enabled(True)
    assert s.fan(0, 0, 0, 0) is not None
    clock.t += 5
    assert s.fan(0, 0, 0, 0) is None                            # stale: nothing on the map
    biped = tof.TofState({"mast_x_m": 0.0})
    assert not biped.present()
    biped.add_events(events(frame()))
    assert biped.present()                                      # a robot whose description is silent, once a frame is heard
    s.reset()                                                   # another robot answers: to be heard again
    assert heard == [1, 1] and not s.present() and s.store.status() == tof.TofStatus() and s.fan(0, 0, 0, 0) is None
    s.add_events(events(frame()))
    assert s.present() and s.fan(0, 0, 0, 0) is not None


# ---- painting, offscreen -------------------------------------------------------------------------------------------
def _view(qtbot, state, w=W, h=H, compact=False, name="mast"):
    from PyQt6.QtGui import QColor, QImage

    from robo.console.camera import CameraView
    v = CameraView(name)
    qtbot.addWidget(v)
    v.compact = compact
    v.image = QImage(W, H, QImage.Format.Format_RGB32)
    v.image.fill(QColor("#404040"))
    v.capture_t = 1.0
    v.tof_state = state
    v.age_s = lambda: 0.1               # the frame's age tag would otherwise change between two grabs
    v.resize(w, h)
    return v


def _px(img, x, y):
    c = img.pixelColor(int(round(x)), int(round(y)))
    return c.red(), c.green(), c.blue()


def scene(boot_ns=1_000_000_000) -> tof.TofFrame:
    """A wall 2.1 m away above the open floor, a box at 0.42 m in the lower left, no target in the top right corner, and
    one zone the sensor does not vouch for."""
    zones = open_floor()
    zones.update({(r, c): 2100 + 15 * c for r in range(5) for c in range(8)})
    zones.update({(r, c): 420 for r in (3, 4, 5, 6) for c in (0, 1, 2)})
    zones.update({(0, 7): 0, (0, 6): 0, (1, 7): 0})
    return frame(boot_ns, zones=zones, status={(1, 5): 13})


def _save(image, name: str) -> None:
    """ROBO_TOF_SHOTS=docs/img keeps the pictures the documents show."""
    shots = os.environ.get("ROBO_TOF_SHOTS")
    if shots:
        os.makedirs(shots, exist_ok=True)
        image.save(os.path.join(shots, name))


def test_zones_are_drawn_over_the_sensors_camera_and_scale_with_the_widget(qtbot, tmp_path):
    clock = Clock()
    state = tof.TofState(GEOM, True, clock)
    state.add_events(events(scene()))
    for w, h in ((W, H), (W // 2, H // 2), (1000, 750)):
        shot = _view(qtbot, state, w, h).grab().toImage()
        plain = _view(qtbot, tof.TofState(GEOM, True, clock), w, h).grab().toImage()
        assert shot != plain
        lens, m = state.lens(w / h), state.mount()
        box = tof.zone_quad(lens, m, scene(), 5, 1)             # the box's middle zone: red-amber, near
        cu, cv = sum(q[0] for q in box) / 4 * w, sum(q[1] for q in box) / 4 * h
        wall = tof.zone_quad(lens, m, scene(), 3, 5)            # the wall: green-blue, far
        wu, wv = sum(q[0] for q in wall) / 4 * w, (wall[0][1] * 0.8 + wall[2][1] * 0.2) * h      # off the label's text
        r, g, b = _px(shot, cu + (wall[1][0] - wall[0][0]) * w * 0.3, cv - (box[2][1] - box[0][1]) * h * 0.3)
        assert r > g > b and r > 100, f"the near zone is not warm at {w}x{h}: {(r, g, b)}"
        r, g, b = _px(shot, wu, wv)
        assert g > r and g > 90, f"the far zone is not green at {w}x{h}: {(r, g, b)}"
        gone = tof.zone_quad(lens, m, scene(), 0, 7)            # no target: only an outline, the middle is the picture's
        gu, gv = sum(q[0] for q in gone) / 4 * w, max(4.0, (gone[2][1] - 0.03) * h)
        assert _px(shot, gu, gv) == _px(plain, gu, gv), f"a zone with no target was filled at {w}x{h}"
        if (w, h) == (W, H):
            _save(shot, "tof-zones-over-video.png")


def test_switch_off_stale_and_another_camera_draw_nothing(qtbot):
    clock = Clock()
    state = tof.TofState(GEOM, True, clock)
    state.add_events(events(scene()))
    plain = _view(qtbot, tof.TofState(GEOM, True, clock)).grab().toImage()
    assert _view(qtbot, state).grab().toImage() != plain
    other, bare = _view(qtbot, state, name="overview"), _view(qtbot, tof.TofState(GEOM, True, clock), name="overview")
    assert other.grab().toImage() == bare.grab().toImage()
    state.set_enabled(False)
    assert _view(qtbot, state).grab().toImage() == plain
    state.set_enabled(True)
    clock.t += tof.STALE_S + 0.1
    assert _view(qtbot, state).grab().toImage() == plain
    compact = _view(qtbot, state, 216, 162, compact=True)       # the map's inset: no labels, still drawn when fresh
    state.add_events(events(frame(2_000_000_000)))
    assert compact.grab().toImage() != _view(qtbot, tof.TofState(GEOM, True, clock), 216, 162, compact=True).grab().toImage()


def test_the_status_line_and_the_boxes_appear_with_the_first_frame(qtbot):
    from robo.console.tabs.state import StateTab
    from tests.test_schematic import description
    clock = Clock()
    for geometry, described in ((dict(GEOM), True), ({"mast_x_m": 0.08}, False)):
        d = description(**geometry)
        t = StateTab(d)
        qtbot.addWidget(t)
        t.show()
        state = tof.TofState(d.geometry, True, clock)
        t.perception.set_tof_state(state)
        t.show_tof(state.store.status(), state.present())
        assert not t.tof_row.isVisible() and not t.perception.tof_box.isVisible(), "described or not: nothing until a frame"
        state.add_events(events(*[frame(k * 100_000_000, zones={(3, 3): 560}) for k in range(5)]))
        t.show_tof(state.store.status(), state.present())
        assert t.tof_row.isVisible() and t.perception.tof_box.isVisible()
        assert t.tof_text.text() == "8x8  ·  10.0 Hz  ·  nearest 0.56 m  ·  64 of 64 zones valid"
        t.show_tof(state.store.status(), state.present(), state.basis())
        assert ("placed from the robot's description. The camera: the description's mast_fov_deg." if described else
                "does not place the sensor; assumed: a field of 45 degrees, the sensor at the lens") in t.tof_text.toolTip()
        clock.t += 2.0
        t.show_tof(state.store.status(), state.present())
        assert t.tof_text.text().startswith("STALE") and t.tof_text.property("how") == "bad"
        t.perception.tof_box.setChecked(False)
        assert not state.enabled
        state.reset()                                           # another robot answers: nothing again
        t.show_tof(state.store.status(), state.present())
        assert not t.tof_row.isVisible() and not t.perception.tof_box.isVisible()
        clock.t += 100


def test_the_map_draws_the_fan_from_the_pose_and_the_switch_hides_it(qtbot):
    from PyQt6.QtCore import QPointF

    from robo.console.tabs.map import MapTab
    from tests.test_schematic import description, state as robot_state
    clock = Clock()
    t = MapTab(description(**GEOM))
    qtbot.addWidget(t)
    t.resize(1180, 640)
    t.show()
    st = tof.TofState(t.d.geometry, True, clock)
    t.set_tof_state(st)
    assert not t.tof_box.isVisible() and t.canvas.tof_fan is None      # the description has the keys; no frame yet
    assert not any(words.startswith("range sensor") for _, words in t.canvas.legend_rows())
    t.show_pose(pb.PoseEstimate(map_id="m", map_pose=pb.Pose2D(x_m=1.0, y_m=0.5, yaw_rad=0.0), state=pb.POSE_TRACKING))
    t.show_state(robot_state(30.0, None))
    zones = open_floor()
    zones.update({(3, c): 800 for c in range(8)})
    before = t.canvas.grab().toImage()
    st.add_events(events(frame(zones=zones)))
    fan = t.canvas.tof_fan
    assert fan is not None and fan.yaw == pytest.approx(math.radians(30)) and t.tof_box.isVisible()
    assert fan.nearest_standing_m() == pytest.approx(0.8 * math.cos(0.5 * ZONE))
    assert any(words.startswith("range sensor, nearest 0.80 m") for _, words in t.canvas.legend_rows())
    after = t.canvas.grab().toImage()
    end = t.canvas.to_screen(fan.rays[4].x, fan.rays[4].y)
    assert isinstance(end, QPointF) and _px(after, end.x(), end.y()) != _px(before, end.x(), end.y())
    t.show_pose(pb.PoseEstimate(map_id="m", map_pose=pb.Pose2D(x_m=1.0, y_m=0.5, yaw_rad=math.pi), state=pb.POSE_TRACKING))
    st.add_events(events(scene(2_000_000_000)))                 # the documents' picture: the rover facing up the screen
    assert t.canvas.tof_fan.yaw == pytest.approx(math.pi + math.radians(30))
    _save(t.canvas.grab().toImage(), "tof-fan-on-map.png")
    t.tof_box.setChecked(False)
    assert not st.enabled and t.canvas.tof_fan is None
    assert not any(words.startswith("range sensor") for _, words in t.canvas.legend_rows())
    t.tof_box.setChecked(True)
    assert t.canvas.tof_fan is not None
    st.reset()
    assert not t.tof_box.isVisible() and t.canvas.tof_fan is None
    clock.t += 5.0
    t.tick()
    assert t.canvas.tof_fan is None                             # the frames stopped: the fan goes at the next tick


def test_the_map_tabs_range_zones_box_hides_the_zones_on_the_inset(qtbot):
    from tests.test_console_map_viewpoint import camera_tab
    t, mast = camera_tab(qtbot)
    st = tof.TofState(GEOM, True, Clock())
    t.canvas.inset.age_s = mast.age_s = lambda: 0.1             # as in _view: the age tag must not change between two grabs
    t.set_tof_state(st)
    mast._on_frame(_view(qtbot, None).image, 1.0, 1.0)
    plain = t.canvas.inset.grab().toImage()
    st.add_events(events(scene()))
    drawn = t.canvas.inset.grab().toImage()
    assert t.tof_box.isVisible() and t.tof_box.isChecked() and drawn != plain
    t.tof_box.click()
    assert not st.enabled and t.canvas.inset.grab().toImage() == plain
    st.set_enabled(True)                                        # switched on in the Current state tab
    assert t.tof_box.isChecked() and t.canvas.inset.grab().toImage() == drawn


def test_the_window_hears_the_frames_on_the_bus(qtbot, tmp_path, monkeypatch):
    """A fake robot's `rec/events` on a bus of the test's own reaches the store the three views share."""
    import uuid

    from robo.console.bridge import BusBridge
    monkeypatch.setenv("ROBO_NS", f"t{uuid.uuid4().hex[:8]}")
    b = bus.Bus(connect=[], scouting=False, listen=[])
    try:
        bridge = BusBridge(b, "rover")
        state = tof.TofState(GEOM)
        bridge.rec_events.connect(state.add_events)
        b.publish(bus.rec_events_key("rover"), events(frame(zones={(3, 3): 560})))
        qtbot.waitUntil(lambda: state.store.count == 1, timeout=5000)
        assert state.store.status().nearest_mm == 560
        bridge.close()
    finally:
        b.close()
