"""Ask one vision model about every frame of the set (robo-control#99, docs/2026-12-10-floor-second-opinion.md).

  floor_opinion_ask.py --model M --host URL --tag T [--stage dev|held|both] [--variants plain,outline,zoom] [--pause 2]

Request shape is the labeller's (robo/labeller/ollama.py): /api/chat, stream false, think false, structured output (format), temperature 0, seed 42,
num_ctx 8192, keep_alive 2m. One request at a time, `--pause` seconds between requests. Stage dev: three prompt variants on the 40-frame development
slice (build/split.json); the best variant by the dev score is frozen for stage held (the other 129 frames). Replies are appended to
build/replies/T.jsonl (one JSON line per request) so a stopped run resumes. Never a cloud model: names ending in cloud are refused.
"""
import argparse
import base64
import json
import os
import random
import sys
import time
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
from robo import egress  # noqa: E402  (camera pictures go only to a local endpoint and a local model: docs/privacy.md)
SET = os.path.join(ROOT, "build", "set")

SCHEMA = {"type": "object",
          "properties": {"ahead": {"type": "string", "enum": ["floor", "obstacle", "unsure"]},
                         "what": {"type": "string"},
                         "distance": {"type": "string", "enum": ["touching", "near", "far", "none"]}},
          "required": ["ahead", "what", "distance"]}

COMMON = ("Reply with JSON only, exactly this shape: {\"ahead\": \"floor\" | \"obstacle\" | \"unsure\", \"what\": \"<five words>\", \"distance\": \"touching|near|far|none\"}. "
          "\"floor\" means the area is bare drivable floor (carpet, including carpet in sunlight, in shadow, or a different carpet colour). "
          "\"obstacle\" means anything that is not floor stands in or touches the area or blocks the way: a wall, furniture leg, box, bin or tray (even a clear, white or low one), "
          "a cable, clothing, a person's foot, a dog. \"distance\" is how far the nearest obstacle is from the robot (\"none\" when floor). "
          "Answer \"floor\" only if you are sure the whole area is bare floor; answer \"unsure\" if you cannot tell.")
PROMPTS = {
    "plain": ("This picture is from the camera of a small wheeled robot, whose lens is 16 cm above the floor and looks straight ahead. "
              "The robot is about to creep straight ahead, a strip of floor 26 cm wide, starting at the bottom of the picture. "
              "Look at the floor straight ahead in the bottom centre of the picture, out to about one metre. Is it free floor or is there an obstacle? " + COMMON),
    "outline": ("This picture is from the camera of a small wheeled robot, whose lens is 16 cm above the floor and looks straight ahead. "
                "The yellow outline drawn on the floor is the strip, 26 cm wide, that the robot's body would sweep next if it crept straight ahead. "
                "Look at the marked area and the floor right around it. Is the marked area free floor or is there an obstacle in or touching it? " + COMMON),
    "zoom": ("These two pictures are from the camera of a small wheeled robot, whose lens is 16 cm above the floor. The first is the whole view with a yellow outline "
             "drawn on the floor: the strip, 26 cm wide, that the robot's body would sweep next if it crept straight ahead. The second is a zoomed crop of the same view "
             "around the strip (without the outline). Is the marked area free floor or is there an obstacle in or touching it? " + COMMON),
}


def b64(path):
    return base64.b64encode(open(path, "rb").read()).decode()


def images_for(variant, c):
    if variant == "plain":
        return [b64(os.path.join(SET, c["jpg"]))]
    if variant == "outline":
        return [b64(os.path.join(SET, c["outlined"]))]
    return [b64(os.path.join(SET, c["outlined"])), b64(os.path.join(SET, c["zoom"]))]


def post(host, body, timeout=180):
    egress.require_pictures_ok(host, body["model"], "floor-opinion pictures")     # raises before any picture is sent
    req = urllib.request.Request(host + "/api/chat", data=json.dumps(body).encode(), headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read())


def ask(host, model, variant, c, think=True):
    body = {"model": model, "stream": False, "format": SCHEMA, "keep_alive": "2m",
            "options": {"temperature": 0, "seed": 42, "num_ctx": 8192, "num_predict": 200},
            "messages": [{"role": "user", "content": PROMPTS[variant], "images": images_for(variant, c)}]}
    if think:
        body["think"] = False
    t0 = time.time()
    try:
        r = post(host, body)
        err = None
    except urllib.error.HTTPError as e:
        err = "%s %s" % (e.code, e.read()[:200])
        if think and e.code == 400:
            return ask(host, model, variant, c, think=False)
        r = {}
    except Exception as e:  # noqa: BLE001
        err = repr(e)
        r = {}
    dt = time.time() - t0
    text = (r.get("message") or {}).get("content", "")
    parsed = None
    try:
        p = json.loads(text)
        if p.get("ahead") in ("floor", "obstacle", "unsure"):
            parsed = p
    except Exception:  # noqa: BLE001
        pass
    return dict(raw=text, parsed=parsed, latency_s=round(dt, 2), error=err, eval_count=r.get("eval_count"), load_s=round((r.get("load_duration") or 0) / 1e9, 2))


def score(rows, labels):
    """Dev score: P(floor | floor frames) - 3 P(floor | obstacle frames); malformed counts as unsure."""
    fl = [r for r in rows if labels[r["id"]]["cls"] == "floor"]
    ob = [r for r in rows if labels[r["id"]]["cls"] == "obstacle"]
    a = sum(1 for r in fl if (r["parsed"] or {}).get("ahead") == "floor") / max(1, len(fl))
    b = sum(1 for r in ob if (r["parsed"] or {}).get("ahead") == "floor") / max(1, len(ob))
    return a - 3 * b, a, b


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", required=True)
    ap.add_argument("--host", default="http://127.0.0.1:11434")
    ap.add_argument("--tag", required=True)
    ap.add_argument("--stage", default="both")
    ap.add_argument("--variants", default="plain,outline,zoom")
    ap.add_argument("--pause", type=float, default=2.0)
    ap.add_argument("--freeze", default="")
    a = ap.parse_args()
    if a.model.endswith("cloud"):
        sys.exit("refusing a cloud model")
    try:
        egress.require_pictures_ok(a.host, a.model, "floor-opinion pictures")
    except (egress.ImageEgressRefused, egress.VerdictUnavailable) as e:
        sys.exit(f"refusing: {e}")
    labels = json.load(open(os.path.join(ROOT, "build", "labels.json")))
    split_path = os.path.join(ROOT, "build", "split.json")
    if not os.path.exists(split_path):
        rng = random.Random(7)
        by = {}
        for i, v in sorted(labels.items()):
            by.setdefault(v["kind"], []).append(i)
        dev = []
        for kind, n in (("obstacle", 20), ("floor_free", 12), ("floor_hand", 2), ("floor_wrong", 3), ("floor_doubtful", 3)):
            dev += rng.sample(by[kind], n)
        json.dump(dict(dev=sorted(dev)), open(split_path, "w"), indent=1)
    dev = json.load(open(split_path))["dev"]
    held = [i for i in sorted(labels) if i not in set(dev)]
    os.makedirs(os.path.join(ROOT, "build", "replies"), exist_ok=True)
    out = os.path.join(ROOT, "build", "replies", a.tag + ".jsonl")
    done = {}
    if os.path.exists(out):
        for ln in open(out):
            r = json.loads(ln)
            done[(r["id"], r["variant"])] = r
    f = open(out, "a")

    def run(ids, variant):
        rows = []
        for i in ids:
            if (i, variant) in done:
                rows.append(done[(i, variant)])
                continue
            r = ask(a.host, a.model, variant, labels[i])
            r.update(id=i, variant=variant, model=a.model, tag=a.tag)
            f.write(json.dumps(r) + "\n")
            f.flush()
            rows.append(r)
            done[(i, variant)] = r
            print(a.tag, variant, i, (r["parsed"] or {}).get("ahead"), r["latency_s"], r["error"] or "", flush=True)
            time.sleep(a.pause)
        return rows

    best = a.freeze
    if a.stage in ("dev", "both"):
        res = {}
        for v in a.variants.split(","):
            rows = run(dev, v)
            res[v] = score(rows, labels)
            print("DEV", a.tag, v, "score %.2f floor-answered-on-floor %.2f floor-answered-on-obstacle %.2f" % res[v], flush=True)
        best = max(res, key=lambda k: res[k][0])
        json.dump(dict(model=a.model, scores=res, frozen=best), open(os.path.join(ROOT, "build", "replies", a.tag + ".frozen.json"), "w"))
        print("FROZEN", a.tag, best, flush=True)
    if a.stage in ("held", "both"):
        if not best:
            best = json.load(open(os.path.join(ROOT, "build", "replies", a.tag + ".frozen.json")))["frozen"]
        run(held, best)
    print("DONE", a.tag, flush=True)


if __name__ == "__main__":
    main()
