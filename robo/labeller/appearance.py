"""What a box looked like, and whether two crops show the same thing (docs/labeller.md, "Seeing the same thing twice").

**A view** is one sighting's crop: the JPEG inside the box with a border (`BORDER` of its size, at least 3 px), the
keyframe id, the camera's map position and the bearing, the crop's SIFT features (computed once, at most `MAX_FEATURES`,
kept as uint8 descriptors and float32 points) and a small colour signature. A crop under `MIN_CROP_PX` on a side has no
view (nothing to match).

**Features.** The crop is shrunk to at most `FEATURE_PX` on its long side, SIFT finds up to `MAX_FEATURES` points
(contrast threshold lowered: the lab's objects are poorly textured), descriptors are matched with Lowe's ratio test
(`RATIO`) and a homography is fitted to the matches with RANSAC (`RANSAC_PX`); the inliers are reported. A fit is
accepted only if its inliers are spread over a quarter of the crop and it does not collapse or blow up the crop (the
area of the warped crop is between 1/8 and 8 times). `SAME_INLIERS` (12) inliers decide *same*.

**What the features can say.** *Same* when the inliers reach `SAME_INLIERS`. *Different* only when both crops are
textured (`TEXTURED` points), the two views were taken from nearly one viewpoint (`SAME_VANTAGE_*`: a nearby camera,
a similar bearing), no inlier at all was found *and* the colours are apart by `COLOUR_WITH_FEATURES`: a failed match
alone proves nothing (measured on the real keyframes of 2026-12-09: a third of the pairs the old rule merged, from one
viewpoint, had no inlier), nor does a viewpoint far from the stored ones. Otherwise the features are silent. (Measured
on the same keyframes: 52 % of same-viewpoint pairs of one object had 12 or more inliers, 1.6 % of pairs of different
things of one frame did.)

**The fallback** (honest and cheap, for the white desk leg or the cable on carpet): a 16-bin colour signature (12 hue
bins for pixels with saturation, 4 value bins for the grey ones, so that white against white is the same whatever the
hue noise) compared by the Bhattacharyya distance (0 same, 1 different): `COLOUR_SAME` or less is *similar*,
`COLOUR_DIFFERENT` or more is *different*, between is neutral. (Real keyframes: 4 % of the pairs the old rule merged were
0.8 or more apart, 31 % of the pairs of different things of one frame.)

`compare(new, views)` returns the verdict with the path that gave it. Kinds: `features_same`, `features_different`,
`colour_different`, `colour_similar`, `neutral`, `no_crop`.
"""
from __future__ import annotations

import itertools
import math
from dataclasses import dataclass, field

import numpy as np

try:
    import cv2
except ImportError:           # appearance is then off: every comparison says `no_crop`
    cv2 = None

_UIDS = itertools.count(1)
BORDER = 0.08
MIN_CROP_PX = 16
FEATURE_PX = 192
MAX_FEATURES = 120
CONTRAST = 0.02
RATIO = 0.8
RANSAC_PX = 5.0
SAME_INLIERS = 12
SAME_INLIERS_CONFIDENT = 15
DIFFERENT_INLIERS = 0
TEXTURED = 40
SAME_VANTAGE_CAMERA_M = 1.0
SAME_VANTAGE_BEARING_RAD = math.radians(30.0)
COLOUR_SAME = 0.30
COLOUR_DIFFERENT = 0.80
COLOUR_WITH_FEATURES = 0.55
COLOUR_NEUTRAL_MAX = 0.45    # between COLOUR_SAME and this the colours do not object to a merge by geometry and names
MAX_VIEWS = 6
MIN_AZIMUTH_GAP_RAD = math.radians(12.0)
JPEG_QUALITY = 85

FEATURES_SAME, FEATURES_DIFFERENT = "features_same", "features_different"
COLOUR_SIMILAR, COLOUR_DIFF, NEUTRAL, NO_CROP = "colour_similar", "colour_different", "neutral", "no_crop"


@dataclass
class View:
    kf: int
    cam_x: float
    cam_y: float
    bearing: float
    crop_jpeg: bytes
    width: int
    height: int
    kp: np.ndarray                  # (n, 2) float32, in the shrunk crop's pixels
    desc: np.ndarray                # (n, 128) uint8
    shrunk: tuple[int, int]         # the size the features were found at
    colour: np.ndarray              # (16,) float32, sums to 1
    uid: int = field(default_factory=lambda: next(_UIDS))
    _sift_inliers: dict = field(default_factory=dict, repr=False)
    context_jpeg: bytes = b""       # the whole keyframe, shrunk, with the box outlined (the same-item judge's context)

    @property
    def textured(self) -> bool:
        return len(self.kp) >= TEXTURED

    @property
    def nbytes(self) -> int:
        return len(self.crop_jpeg) + self.kp.nbytes + self.desc.nbytes + self.colour.nbytes

    @property
    def area(self) -> int:
        return self.width * self.height

    def decode(self):
        """The crop as a BGR array (for the contact sheet and for the model's question)."""
        return cv2.imdecode(np.frombuffer(self.crop_jpeg, np.uint8), cv2.IMREAD_COLOR)


def available() -> bool:
    return cv2 is not None


def decode_jpeg(jpeg: bytes):
    """The keyframe's pixels (BGR), or None when OpenCV is missing or the bytes are not an image."""
    if cv2 is None:
        return None
    return cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)


def colour_signature(bgr) -> np.ndarray:
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    h, s, v = hsv[..., 0].ravel(), hsv[..., 1].ravel(), hsv[..., 2].ravel()
    chroma = (s >= 40) & (v >= 40)
    sig = np.zeros(16, np.float32)
    sig[:12] = np.bincount((h[chroma].astype(np.int32) * 12) // 180, minlength=12)[:12]
    grey = ~chroma
    sig[12:] = np.bincount(np.minimum(v[grey].astype(np.int32) // 64, 3), minlength=4)[:4]
    total = float(sig.sum())
    return sig / total if total > 0 else sig


def colour_distance(a: np.ndarray, b: np.ndarray) -> float:
    """Bhattacharyya distance of two signatures: 0 same, 1 nothing in common."""
    bc = float(np.sum(np.sqrt(a * b)))
    return math.sqrt(max(0.0, 1.0 - bc))


_sift = None


def _detector():
    global _sift
    if _sift is None:
        _sift = cv2.SIFT_create(nfeatures=MAX_FEATURES, contrastThreshold=CONTRAST)
    return _sift


CONTEXT_PX = 320


def context_picture(img, box_px: tuple[float, float, float, float]) -> bytes:
    """The whole keyframe shrunk to CONTEXT_PX on its long side, the box outlined in red, as a JPEG."""
    if cv2 is None or img is None:
        return b""
    h, w = img.shape[:2]
    k = min(1.0, CONTEXT_PX / max(h, w))
    small = cv2.resize(img, (max(1, round(w * k)), max(1, round(h * k))), interpolation=cv2.INTER_AREA)
    u1, v1, u2, v2 = (int(round(c * k)) for c in box_px)
    cv2.rectangle(small, (u1, v1), (u2, v2), (0, 0, 255), 2)
    ok, enc = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 70])
    return enc.tobytes() if ok else b""


def make_view(img, box_px: tuple[float, float, float, float], kf: int, cam_x: float, cam_y: float,
              bearing: float, context: bool = False) -> View | None:
    """The view of a box (u1, v1, u2, v2 in the image's pixels) in a decoded keyframe, or None when it is too small.
    With `context`, the view also keeps the whole picture with the box outlined (for the same-item judge)."""
    if cv2 is None or img is None:
        return None
    ih, iw = img.shape[:2]
    u1, v1, u2, v2 = box_px
    bw, bh = u2 - u1, v2 - v1
    bx, by = max(3.0, BORDER * bw), max(3.0, BORDER * bh)
    x1, y1 = max(0, int(math.floor(u1 - bx))), max(0, int(math.floor(v1 - by)))
    x2, y2 = min(iw, int(math.ceil(u2 + bx))), min(ih, int(math.ceil(v2 + by)))
    if x2 - x1 < MIN_CROP_PX or y2 - y1 < MIN_CROP_PX:
        return None
    crop = img[y1:y2, x1:x2]
    ok, enc = cv2.imencode(".jpg", crop, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
    if not ok:
        return None
    return _view_of_crop(crop, enc.tobytes(), kf, cam_x, cam_y, bearing,
                         context_picture(img, box_px) if context else b"")


def view_from_jpeg(jpeg: bytes, kf: int, cam_x: float, cam_y: float, bearing: float,
                   size: tuple[int, int] | None = None) -> View | None:
    """The view of a stored crop (the test fixture's, a mirror's): features and colour found again from the picture.
    `size` (width, height) is the crop's size when it was taken, where the stored picture was shrunk."""
    if cv2 is None:
        return None
    crop = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    if crop is None:
        return None
    v = _view_of_crop(crop, jpeg, kf, cam_x, cam_y, bearing, b"")
    if size is not None:
        v.width, v.height = size
    return v


def _view_of_crop(crop, jpeg: bytes, kf: int, cam_x: float, cam_y: float, bearing: float, context_jpeg: bytes) -> View:
    h, w = crop.shape[:2]
    k = min(1.0, FEATURE_PX / max(h, w))
    small = cv2.resize(crop, (max(1, round(w * k)), max(1, round(h * k))), interpolation=cv2.INTER_AREA) if k < 1 else crop
    kps, desc = _detector().detectAndCompute(cv2.cvtColor(small, cv2.COLOR_BGR2GRAY), None)
    if desc is None or not len(kps):
        kp_arr, desc_arr = np.zeros((0, 2), np.float32), np.zeros((0, 128), np.uint8)
    else:
        kp_arr = np.array([k_.pt for k_ in kps], np.float32)
        desc_arr = np.clip(np.rint(desc), 0, 255).astype(np.uint8)
    inner = crop[int(0.1 * h):max(int(0.1 * h) + 1, int(0.9 * h)), int(0.1 * w):max(int(0.1 * w) + 1, int(0.9 * w))]
    return View(kf=kf, cam_x=cam_x, cam_y=cam_y, bearing=bearing, crop_jpeg=jpeg, width=w, height=h,
                kp=kp_arr, desc=desc_arr, shrunk=(small.shape[1], small.shape[0]), colour=colour_signature(inner),
                context_jpeg=context_jpeg)


def inliers(a: View, b: View) -> int:
    """SIFT matches of two crops that agree with one homography (module docstring); 0 when too few to fit."""
    if len(a.kp) < 8 or len(b.kp) < 8:
        return 0
    key = b.uid
    if key in a._sift_inliers:
        return a._sift_inliers[key]
    n = 0
    matcher = cv2.BFMatcher(cv2.NORM_L2)
    pairs = matcher.knnMatch(a.desc.astype(np.float32), b.desc.astype(np.float32), k=2)
    good = [p[0] for p in pairs if len(p) == 2 and p[0].distance < RATIO * p[1].distance]
    if len(good) >= 8:
        src = np.float32([a.kp[m.queryIdx] for m in good])
        dst = np.float32([b.kp[m.trainIdx] for m in good])
        hom, mask = cv2.findHomography(src, dst, cv2.RANSAC, RANSAC_PX)
        if hom is not None and mask is not None:
            keep = mask.ravel().astype(bool)
            cnt = int(keep.sum())
            if cnt >= 4 and _plausible(hom, a, b, src[keep], dst[keep]):
                n = cnt
    a._sift_inliers[key] = n
    return n


def _plausible(hom, a: View, b: View, src, dst) -> bool:
    aw, ah = a.shrunk
    bw, bh = b.shrunk
    corners = np.float32([[0, 0], [aw, 0], [aw, ah], [0, ah]]).reshape(-1, 1, 2)
    warped = cv2.perspectiveTransform(corners, hom).reshape(-1, 2)
    area = 0.5 * abs(sum(warped[i][0] * warped[(i + 1) % 4][1] - warped[(i + 1) % 4][0] * warped[i][1]
                         for i in range(4)))
    ratio = area / max(1.0, bw * bh)          # the warped crop's area against the other crop's
    if not (1 / 8 <= ratio <= 8):
        return False
    spread_a = (np.ptp(src[:, 0]) / max(1, aw)) * (np.ptp(src[:, 1]) / max(1, ah))
    spread_b = (np.ptp(dst[:, 0]) / max(1, bw)) * (np.ptp(dst[:, 1]) / max(1, bh))
    return spread_a >= 0.25 * 0.25 and spread_b >= 0.25 * 0.25


def same_vantage(a: View, b: View) -> bool:
    d = math.hypot(a.cam_x - b.cam_x, a.cam_y - b.cam_y)
    dphi = abs(math.atan2(math.sin(a.bearing - b.bearing), math.cos(a.bearing - b.bearing)))
    return d <= SAME_VANTAGE_CAMERA_M and dphi <= SAME_VANTAGE_BEARING_RAD


@dataclass
class Verdict:
    kind: str
    inliers: int = 0
    colour: float = 1.0
    best: View | None = None


def compare(new: View | None, views: list[View]) -> Verdict:
    """The new crop against a track's stored views (module docstring)."""
    if cv2 is None or new is None or not views:
        return Verdict(NO_CROP)
    best_n, best_view = 0, None
    vantage_n: int | None = None
    for v in views:
        n = inliers(new, v) if (new.textured and v.textured) else 0
        if n > best_n:
            best_n, best_view = n, v
        if new.textured and v.textured and same_vantage(new, v):
            vantage_n = n if vantage_n is None else max(vantage_n, n)
    cd = min(colour_distance(new.colour, v.colour) for v in views)
    if best_n >= SAME_INLIERS:
        return Verdict(FEATURES_SAME, best_n, cd, best_view)
    if vantage_n is not None and vantage_n <= DIFFERENT_INLIERS and cd >= COLOUR_WITH_FEATURES:
        return Verdict(FEATURES_DIFFERENT, vantage_n, cd)
    if cd >= COLOUR_DIFFERENT:
        return Verdict(COLOUR_DIFF, best_n, cd)
    if cd <= COLOUR_SAME:
        return Verdict(COLOUR_SIMILAR, best_n, cd)
    return Verdict(NEUTRAL, best_n, cd)


def azimuth(view: View, x: float, y: float) -> float:
    """The direction from the object at (x, y) to the camera that took the view."""
    return math.atan2(view.cam_y - y, view.cam_x - x)


def _angle_gap(a: float, b: float) -> float:
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


def keep_diverse(views: list[View], x: float, y: float, limit: int = MAX_VIEWS) -> list[View]:
    """At most `limit` views that differ in viewpoint: while there are more, drop the larger-gap-losing member of the
    two with the closest azimuths (the smaller crop of the pair)."""
    views = list(views)
    while len(views) > limit:
        best, pair = float("inf"), (0, 1)
        for i in range(len(views)):
            for j in range(i + 1, len(views)):
                g = _angle_gap(azimuth(views[i], x, y), azimuth(views[j], x, y))
                if g < best:
                    best, pair = g, (i, j)
        drop = pair[0] if views[pair[0]].area <= views[pair[1]].area else pair[1]
        del views[drop]
    return views
