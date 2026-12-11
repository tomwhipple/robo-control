"""Pack the labels, the split and the compact replies into tests/data/floor_second_opinion.json (the pictures stay under build/, not committed)."""
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
B = os.path.join(ROOT, "build")
labels = json.load(open(os.path.join(B, "labels.json")))
for v in labels.values():
    for k in ("jpg", "outlined", "zoom"):
        v.pop(k, None)
split = json.load(open(os.path.join(B, "split.json")))
replies = {}
frozen = {}
for fn in sorted(os.listdir(os.path.join(B, "replies"))):
    p = os.path.join(B, "replies", fn)
    if fn.endswith(".frozen.json"):
        frozen[fn[:-len(".frozen.json")]] = json.load(open(p))
    elif fn.endswith(".jsonl"):
        tag = fn[:-len(".jsonl")]
        rows = []
        for ln in open(p):
            r = json.loads(ln)
            pr = r["parsed"] or {}
            rows.append([r["id"], r["variant"], pr.get("ahead", "malformed"), pr.get("what", r["raw"][:40] if not r["parsed"] else ""), pr.get("distance", ""), r["latency_s"]])
        replies[tag] = dict(columns=["id", "variant", "ahead", "what", "distance", "latency_s"], rows=rows)
os.makedirs(os.path.join(ROOT, "tests", "data"), exist_ok=True)
json.dump(dict(note="robo-control#99 floor second opinion: labels (id -> class, recording, boot time, evidence), the dev split, the frozen variants and every reply. "
                    "Pictures: tools/floor_opinion_build.py rebuilds them from ~/rover-data/recordings.",
               labels=labels, dev=split["dev"], frozen=frozen, replies=replies),
          open(os.path.join(ROOT, "tests", "data", "floor_second_opinion.json"), "w"), separators=(",", ":"))
print(os.path.getsize(os.path.join(ROOT, "tests", "data", "floor_second_opinion.json")))
