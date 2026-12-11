"""Print the per-model summary table (markdown) from build/analysis.json and the frozen files."""
import json
import os

B = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "build")
js = json.load(open(os.path.join(B, "analysis.json")))
print("| model | frozen | dev: obstacle->floor | dev: floor->floor | held: obstacle->floor | held: floor->floor | held: wrongly refused->floor | median s | max s | malformed |")
print("|---|---|---|---|---|---|---|---|---|---|")
for fn in sorted(os.listdir(os.path.join(B, "replies"))):
    if not fn.endswith(".frozen.json"):
        continue
    tag = fn[:-len(".frozen.json")]
    fz = json.load(open(os.path.join(B, "replies", fn)))
    v = fz["frozen"]
    d, h, a = js["%s|%s|dev" % (tag, v)], js["%s|%s|held" % (tag, v)], js["%s|%s|all" % (tag, v)]
    print("| %s | %s | %d / %d | %d / %d | %d / %d (%.1f %%) | %d / %d (%.0f %%) | %d / %d | %.2f | %.2f | %d |" % (
        fz["model"], v, d["danger"], d["n_obstacle"], d["floor_ok"], d["n_floor"], h["danger"], h["n_obstacle"], 100 * h["danger_share"],
        h["floor_ok"], h["n_floor"], 100 * h["floor_share"], h["wrong_ok"], h["n_wrong"], a["median_latency"], a["max_latency"], a["malformed"]))
print()
print("Dev scores of the three variants (floor on floor / floor on obstacle):")
for fn in sorted(os.listdir(os.path.join(B, "replies"))):
    if fn.endswith(".frozen.json"):
        fz = json.load(open(os.path.join(B, "replies", fn)))
        print("- %s: " % fz["model"] + "; ".join("%s %.2f / %.2f" % (k, s[1], s[2]) for k, s in fz["scores"].items()))
