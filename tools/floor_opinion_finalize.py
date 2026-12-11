"""Apply the eye checks to the candidates: floor_opinion_finalize.py SETDIR OUT_LABELS.json
Reads SETDIR/candidates.json; writes the final labels: id -> {cls, kind, rec, t, evidence, beyond_strip, jpg, outlined, zoom}.
cls is one of obstacle, floor, doubtful; kind keeps the finer class (obstacle, floor_wrong, floor_hand, floor_free, floor_doubtful).
Eye checks (contact sheets looked at by eye, 2026-12-10): the drops and the beyond-strip flags below."""
import json
import os
import sys

d, out = sys.argv[1:3]
cands = json.load(open(os.path.join(d, "candidates.json")))
DROP = {"obs_%04d" % n for n in (39, 40, 53, 54, 55, 59)} | {"flo_0173"}   # dog or wall off to the side, strip clear and the truth unclear
BEYOND = {"obs_%04d" % n for n in (18, 19, 20)}                              # pile begins just beyond the strip's far edge (the stop was right; the strip itself is clear)
NOTE = {
    "obs_0037": "dog curled at the strip's right edge", "obs_0038": "dog curled at the strip's right edge, blurred",
    "obs_0056": "dog lying across the strip's left, blurred", "obs_0057": "dog curled at the strip's far edge", "obs_0058": "dog lying across the strip's left, blurred",
    "obs_0041": "ottoman leg in the strip", "obs_0042": "ottoman leg in the strip",
    "obs_0045": "clear plastic bin at the strip's left corner, door beyond", "obs_0046": "clear plastic bin at the strip's left corner, door beyond",
    "obs_0049": "white tray/clear bin at the strip's left (desk leg contact place)", "obs_0050": "clear bin and tower fan at the strip (desk leg contact place)",
    "obs_0051": "clear bin and tower fan at the strip (desk leg contact place)", "obs_0052": "clear bin and tower fan at the strip (desk leg contact place)",
    "obs_0101": "clear white tray in the strip", "obs_0102": "clear white tray in the strip", "obs_0108": "clear plastic bin in the strip, blurred",
    "obs_0094": "clear plastic tray in the strip", "obs_0074": "clear plastic tray in the strip", "obs_0067": "clear plastic tray in the strip",
}
labels = {}
for c in cands:
    if c["id"] in DROP:
        continue
    kind = c["cls"]
    cls = {"obstacle": "obstacle", "floor_doubtful": "doubtful"}.get(kind, "floor")
    ev = NOTE.get(c["id"]) or c["source"]
    if kind == "floor_doubtful":
        ev += "; a dark green garment lies in the strip (soft, low): the stop was doubtful"
    if kind == "floor_wrong":
        ev += "; open carpet, sunlit and shadowed, nothing in the strip"
    labels[c["id"]] = dict(cls=cls, kind=kind, rec=c["rec"], t=c["t"], pan=c["pan"], evidence=ev, beyond_strip=c["id"] in BEYOND,
                           jpg="%s.jpg" % c["id"], outlined="%s_o.jpg" % c["id"], zoom="%s_z.jpg" % c["id"])
json.dump(labels, open(out, "w"), indent=1)
from collections import Counter  # noqa: E402
print(Counter(v["kind"] for v in labels.values()), len(labels))
