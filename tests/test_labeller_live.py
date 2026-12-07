"""OPT-IN live run of the labeller against the lab server's real Ollama (robo-control#99). Skipped in the gate.

    ROBO_LABELLER_LIVE=1 python -m pytest -s tests/test_labeller_live.py      (not through the gate: it needs the
                                                                               network and the GPU)

Sends the benchmark's 15 frames through the service's own path (JPEG over HTTP, the worker thread, the model, reply
handling, placement, merging) at each context size in ROBO_LABELLER_LIVE_CTX (default "8192,16384,98304"; 98304 is
what `qwen3.5:ctx96k` bakes in) and reports, per context: seconds per frame, objects per frame, whether the answers
differ from the recorded benchmark replies, how often the same object got the same name across the frames that show it
(frames grouped by the benchmark's reference.json), and the GPU memory the model holds. The report is printed and
written to $ROBO_LABELLER_LIVE_OUT (default: a file in the temp directory). Only the labeller's own model is unloaded
(keep_alive 0) at the end of each context and of the run; any other model of the same Ollama is left alone.
"""
import collections
import datetime
import json
import os
import statistics
import subprocess
import tempfile
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import pytest

import robo_v1_pb2 as pb
from robo.labeller import merge, ollama, reply
from robo.labeller.service import Labeller, Settings
from robo.testing import labeller_bench as bench

pytestmark = [bench.needs_bench, pytest.mark.timeout(1800),
              pytest.mark.skipif(os.environ.get("ROBO_LABELLER_LIVE") != "1",
                                 reason="opt-in: ROBO_LABELLER_LIVE=1 (needs the lab server's Ollama and its GPU)")]

HOST = os.environ.get("OLLAMA_HOST", ollama.DEFAULT_HOST)
MODEL = os.environ.get("ROBO_LABELLER_MODEL", ollama.DEFAULT_MODEL)
CONTEXTS = [int(c) for c in os.environ.get("ROBO_LABELLER_LIVE_CTX", "8192,16384,98304").split(",")]
IOU_MIN = 0.4                  # the benchmark's own rule for "the same object"


class Frames:
    """The frames over HTTP, as a rover would serve its keyframes."""

    def __init__(self, files):
        data = {f"/kf/{i}.jpg": f.read_bytes() for i, f in enumerate(files)}

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                body = data.get(self.path, b"")
                self.send_response(200 if body else 404)
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

        self.server = ThreadingHTTPServer(("127.0.0.1", 0), H)
        self.url = f"http://127.0.0.1:{self.server.server_address[1]}"
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def close(self):
        self.server.shutdown()
        self.server.server_close()


class FakeBus:
    def __init__(self):
        self.published = []

    def publish(self, key, msg):
        self.published.append((key, msg))

    def subscribe(self, *a, **k):
        pass


def gpu_used_mib() -> int:
    out = subprocess.run(["nvidia-smi", "--query-gpu=memory.used", "--format=csv,noheader,nounits"],
                         capture_output=True, text=True, timeout=20).stdout.strip().splitlines()
    return int(out[0])


def iou(a, b):
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0


def name_consistency(dets_by_frame: dict[str, list[reply.Detection]], ref: dict) -> dict:
    """Across the frames that show the same reference object class: how often a matched detection carries the
    class's most common name (exact words, then compatible by merge's rule)."""
    W, H = 648.0, 486.0
    names_by_cls: dict[str, list[tuple[str, ...]]] = collections.defaultdict(list)
    matched = total = 0
    for stem, objs in ref["frames"].items():
        dets = dets_by_frame.get(stem, [])
        for o in objs:
            total += 1
            best = max(((iou(o["box"], (d.box[0] * W / 1000, d.box[1] * H / 1000, d.box[2] * W / 1000, d.box[3] * H / 1000)), d)
                        for d in dets), default=(0.0, None), key=lambda t: t[0])
            if best[1] is not None and best[0] >= IOU_MIN:
                matched += 1
                names_by_cls[o["cls"]].append(merge.normalise(best[1].label))
    exact = comp = n = 0
    per_cls = {}
    for cls, names in names_by_cls.items():
        if len(names) < 2:
            continue
        mode, count = collections.Counter(names).most_common(1)[0]
        e = sum(1 for x in names if x == mode)
        c = sum(1 for x in names if merge.compatible(x, mode))
        exact, comp, n = exact + e, comp + c, n + len(names)
        per_cls[cls] = {"sightings": len(names), "most common name": " ".join(mode), "same words": e, "compatible": c}
    return {"reference objects": total, "found (IoU >= 0.4, any name)": matched, "sightings in classes seen in 2+ frames": n,
            "same name": round(exact / n, 3) if n else None, "same name after reconciling": round(comp / n, 3) if n else None,
            "classes": per_cls}


def run_context(files, num_ctx, ref):
    frames = Frames(files)
    answers: dict[str, reply.Parsed] = {}
    contents: dict[str, str] = {}
    model = ollama.Ollama(HOST, MODEL, num_ctx=num_ctx, keep_alive="2m")
    model.unload()
    time.sleep(2)
    baseline = gpu_used_mib()
    lab = Labeller(FakeBus(), Settings(host=HOST, model=MODEL, num_ctx=num_ctx, queue_max=len(files) + 1,
                                       snapshot_period_s=3600), model=model)
    real_ask, order, times = model.ask, [], []

    def ask(jpeg, w, h):
        t0 = time.monotonic()
        a = real_ask(jpeg, w, h)
        times.append(time.monotonic() - t0)
        stem = files[len(order)].stem
        order.append(stem)
        contents[stem] = a.content
        answers[stem] = reply.parse_reply(a.content)
        return a

    model.ask = ask
    held = {}
    try:
        lab.start()
        for i, f in enumerate(files):
            cm = pb.CameraModel(name="mast", width=648, height=486, fx=632, fy=632, cx=324, cy=243, mount_x_m=0.08,
                                mount_height_m=0.165, mount_pitch_rad=0.0)
            lab.submit("rover", pb.Keyframe(map_id="live", id=i + 1, station_id=1, pose=pb.Pose2D(), camera=cm,
                                            image_url=f"{frames.url}/kf/{i}.jpg", capture_ns=1 + i))
            if i == 0:
                while len(order) < 1:
                    time.sleep(0.2)
                held = {"gpu_used_mib": gpu_used_mib(), "ps": model.loaded()}
        deadline = time.monotonic() + 900
        while not lab.idle() and time.monotonic() < deadline:
            time.sleep(0.5)
        st = lab.status()
    finally:
        lab.stop()                                 # unloads this model (keep_alive 0)
        frames.close()
    time.sleep(2)
    after = gpu_used_mib()
    ps = [{k: m.get(k) for k in ("name", "size", "size_vram", "context_length")} for m in held.get("ps", [])]
    same = sum(1 for f in files if contents.get(f.stem) == bench.raw(bench.GOOD_MODEL, f)["content"])
    same_objs = sum(1 for f in files if [(d.label, d.box) for d in answers[f.stem].detections]
                    == [(d.label, d.box) for d in reply.parse_reply(bench.raw(bench.GOOD_MODEL, f)["content"]).detections])
    steady = times[1:] or times
    return {"num_ctx": num_ctx, "frames": len(order), "state": st["state"], "model_failures": st["counts"].get("model_failures", 0),
            "seconds per frame": {"first (includes loading)": round(times[0], 2), "median": round(statistics.median(steady), 2),
                                  "worst": round(max(steady), 2), "total": round(sum(times), 1)},
            "objects per frame": {"median": statistics.median(len(a.detections) for a in answers.values()),
                                  "mean": round(statistics.mean(len(a.detections) for a in answers.values()), 2),
                                  "min": min(len(a.detections) for a in answers.values()),
                                  "max": max(len(a.detections) for a in answers.values())},
            "truncated replies": st["counts"].get("truncated_replies", 0), "malformed replies": st["counts"].get("malformed_replies", 0),
            "refused": st["refused"], "placed": {k[7:]: v for k, v in st["counts"].items() if k.startswith("placed_")},
            "unplaced": st["counts"].get("unplaced", 0),
            "reply text identical to the benchmark's (of 15)": same, "same objects as the benchmark's (of 15)": same_objs,
            "gpu": {"baseline_used_mib": baseline, "used_with_model_mib": held.get("gpu_used_mib"),
                    "held_by_model_mib": (held.get("gpu_used_mib") or 0) - baseline, "after_unload_mib": after, "ollama_ps": ps},
            "names": name_consistency({f.stem: answers[f.stem].detections for f in files}, ref),
            "merged": {"objects": st["objects"], "names_reconciled": st["names_reconciled"], "names_exact": st["names_exact"]}}


def test_the_benchmark_frames_through_the_real_service_path_and_real_ollama():
    now = datetime.datetime.now()
    if now.hour * 60 + now.minute >= 21 * 60:
        pytest.skip("after 21:00: the GPU is for the night's work")
    files = bench.frames()
    assert len(files) == 15
    ref = bench.reference()
    before = ollama.Ollama(HOST, MODEL).loaded()
    results = []
    try:
        for ctx in CONTEXTS:
            r = run_context(files, ctx, ref)
            results.append(r)
            print("\n" + json.dumps(r, indent=1))
            assert r["frames"] == 15 and r["model_failures"] == 0
    finally:
        ollama.Ollama(HOST, MODEL).unload()
        out = Path(os.environ.get("ROBO_LABELLER_LIVE_OUT") or Path(tempfile.gettempdir()) / "labeller-live.json")
        out.write_text(json.dumps({"model": MODEL, "host": HOST, "date": now.isoformat(timespec="seconds"),
                                   "loaded before": [m.get("name") for m in before], "results": results}, indent=1))
        print(f"\nreport: {out}")
        time.sleep(1)
        loaded = [m.get("name") for m in ollama.Ollama(HOST, MODEL).loaded()]
        print("models loaded after the run:", loaded)
        assert MODEL not in loaded, "the labeller's model is freed"
