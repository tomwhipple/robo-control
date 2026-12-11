#!/usr/bin/env python3
"""Camera images of the rover's floor sessions stay on the local network (docs/privacy.md).

The owner, 2026-12-11: "make sure that no images are leaving my local network without my approval" ... "that's video
images from these floor sessions. Diagrams in design documents may continue to go to github." ... "analyizing
images on a local model (hosted on Mira/Mac) is OK."

One file, standard library only (Pillow, when installed, tells a photograph from a plot). The same file is in
robo-control and rover-bot (tools/image_guard.py); keep them byte-identical.

  tools/image_guard.py --check-tracked   the gate: every tracked picture, video, PDF with pictures, container of frames
                                         and text carrying a base64 picture is listed in tools/tracked_images.tsv
                                         (path, sha256, kind, note), the checksum holds, a diagram/plot/map is not
                                         photograph-like, and a `camera` row carries the operator's approval or the
                                         `before-rule 2026-12-11` mark.
  tools/image_guard.py --suggest         the manifest lines the unlisted files would need (kinds are guesses)
  tools/image_guard.py                   a Claude Code PreToolUse hook (JSON on stdin; see .claude/settings.json): for a
                                         session whose model is in the cloud, it refuses to read a camera image, send one,
                                         push commits that add one, or write the approval list. Exit code 0 always; a
                                         refusal is a JSON deny decision on stdout.

What counts as a camera image: any JPEG or video; any other raster picture kept in a camera store, or whose content looks
like a photograph or a rendered camera view (plots, maps and diagrams pass); containers of frames (zip, npz, bin ...).
Approval of a file for the hook: a line in ~/.config/image-egress/approved (an absolute path, a directory prefix ending
in "/", or sha256:<hex>), written by the operator only. Out of scope: the biped's and the camera-watcher's own trees.
"""
from __future__ import annotations

import gzip
import hashlib
import ipaddress
import json
import os
import re
import shlex
import subprocess
import sys
import zipfile
from urllib.parse import urlparse

HOME = os.path.expanduser("~")
APPROVED = os.path.join(HOME, ".config/image-egress/approved")
APPROVED_ALSO_PROTECTED = [os.path.join(HOME, ".config/robo-control/image-egress-approved")]
OUT_OF_SCOPE = [os.path.join(HOME, "code/robot") + "/", os.path.join(HOME, "code/camera-watcher") + "/"]
CAMERA_ROOTS = [os.path.join(HOME, "rover-data") + "/", os.path.join(HOME, "lab-sessions") + "/", "/var/lib/rover/"]
CAMERA_PARTS = {"recordings", "keyframes", "frames", "crops", "snapshots", "look", "home-marker", "testdata", "lab-sessions"}
RASTER_EXT = {".png", ".gif", ".webp", ".bmp", ".tif", ".tiff", ".ppm", ".pgm", ".ico", ".icns", ".heic", ".heif", ".avif", ".jp2"}
CAMERA_EXT = {".jpg", ".jpeg", ".jpe", ".mjpg", ".mjpeg", ".mp4", ".m4v", ".mkv", ".avi", ".mov", ".webm", ".mpg", ".mpeg",
              ".h264", ".h265"}
CONTAINER_EXT = {".bin", ".npz", ".npy", ".zip", ".tar", ".gz", ".tgz", ".rrd", ".mcap", ".raw"}
# picture bytes written as text: a JPEG, PNG or WebP header in base64 followed by a long run of base64
B64_PICTURE = re.compile(rb"(/9j/|iVBORw0KGgo|UklGR)[A-Za-z0-9+/\\\r\n]{300,}")
PDF_PICTURES = re.compile(rb"/DCTDecode|/JPXDecode|/Subtype\s*/Image")
JPEG_INSIDE = re.compile(rb"\xff\xd8\xff[\xe0\xe1\xdb\xee]")
PNG_INSIDE = b"\x89PNG\r\n\x1a\n"
LOCAL_NAMES = {"localhost", "mira", "rover", "biped"}
PUSH_REPOS = ("/rover-bot", "/robo-control")
MANIFEST = "tools/tracked_images.tsv"
KINDS = ("diagram", "plot", "map", "screenshot-simulator", "simulator", "data-not-image", "camera")
FLAT_KINDS = ("diagram", "plot", "map")             # content must not look like a photograph
BEFORE_RULE = "before-rule 2026-12-11"
APPROVED_NOTE = re.compile(r"^approved by the operator \d{4}-\d{2}-\d{2}: \S")
NEEDS_APPROVAL = "A camera image needs the operator's approval before it is committed: do not add a `camera` row yourself."
WHY = ("camera images of the floor sessions stay on the local network (the owner, 2026-12-11). Use a local model on "
       "mira or the Mac, or computed measures, and report in text. Only the operator approves an exception "
       "(~/.config/image-egress/approved); do not work round this.")


# --- shared by both modes ---------------------------------------------------------------------------------------

def local_host(host: str) -> bool:
    host = (host or "").strip("[]").lower()
    if not host:
        return False
    if host in LOCAL_NAMES or host.endswith((".local", ".lan", ".ts.net")):
        return True
    try:
        ip = ipaddress.ip_address(host)
    except ValueError:
        return False
    return ip.is_loopback or ip.is_private or ip.is_link_local or ip in ipaddress.ip_network("100.64.0.0/10")


def sha256_of(path: str) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def photo_like(real: str) -> bool:
    """True when a raster picture has photograph-like regions (a camera frame, or one pasted into a figure).
    Plots, maps and diagrams are flat colour with thin lines: a 32x32 tile of one has few distinct colours.
    Raises ImportError when Pillow is not installed (the caller treats that as "not provably a diagram")."""
    from PIL import Image
    Image.MAX_IMAGE_PIXELS = 80_000_000
    im = Image.open(real)
    im = im.convert("RGB")
    scale = max(im.size) / 768.0
    if scale > 1:
        im = im.resize((max(1, int(im.size[0] / scale)), max(1, int(im.size[1] / scale))), Image.NEAREST)
    w, h = im.size
    busy = total = 0
    for y in range(0, h - 31, 32):
        for x in range(0, w - 31, 32):
            total += 1
            if im.crop((x, y, x + 32, y + 32)).getcolors(300) is None:      # more than 300 colours in 1024 pixels
                busy += 1
    return total == 0 or busy >= 6 or busy / total >= 0.04


def carries_picture_text(real: str) -> bool:
    try:
        with open(real, "rb") as f:
            data = f.read(16 << 20)
    except OSError:
        return False
    return B64_PICTURE.search(data) is not None


def sniff(real: str) -> dict:
    """What a file is, by its first bytes and its extension."""
    ext = os.path.splitext(real)[1].lower()
    with open(real, "rb") as f:
        head = f.read(16)
    return {
        "ext": ext, "head": head,
        "jpeg": head.startswith(b"\xff\xd8\xff"),
        "video": head[4:8] == b"ftyp" or head.startswith(b"\x1a\x45\xdf\xa3") or (head.startswith(b"RIFF") and head[8:11] == b"AVI"),
        "raster": (head.startswith((b"\x89PNG", b"GIF8", b"BM", b"II*\x00", b"MM\x00*")) or
                   (head.startswith(b"RIFF") and head[8:12] == b"WEBP") or ext in RASTER_EXT),
        "pdf": head.startswith(b"%PDF"),
        "archive": head.startswith((b"PK\x03\x04", b"\x1f\x8b")) or ext in CONTAINER_EXT,
    }


def container_holds_pictures(real: str) -> bool:
    """A container (zip, gzip, anything) with pictures in it: members named like pictures, or JPEG/PNG bytes."""
    try:
        with open(real, "rb") as f:
            head = f.read(4)
        if head == b"PK\x03\x04":
            z = zipfile.ZipFile(real)
            for info in z.infolist():
                if os.path.splitext(info.filename)[1].lower() in CAMERA_EXT | RASTER_EXT:
                    return True
                with z.open(info) as m:
                    first = m.read(8)
                if first.startswith((b"\xff\xd8\xff", b"\x89PNG")):
                    return True
            return False
        if head[:2] == b"\x1f\x8b":
            with gzip.open(real, "rb") as g:
                data = g.read(64 << 20)
        else:
            with open(real, "rb") as f:
                data = f.read(64 << 20)
    except (OSError, zipfile.BadZipFile, EOFError):
        return True                                   # cannot tell: not "no pictures"
    return JPEG_INSIDE.search(data) is not None or PNG_INSIDE in data


def pillow_missing() -> bool:
    try:
        import PIL  # noqa: F401
        return False
    except ImportError:
        return True


# --- --check-tracked --------------------------------------------------------------------------------------------

def repo_root() -> str:
    here = os.path.dirname(os.path.abspath(__file__))
    r = subprocess.run(["git", "-C", here, "rev-parse", "--show-toplevel"], capture_output=True, text=True)
    return r.stdout.strip() if r.returncode == 0 and r.stdout.strip() else os.path.dirname(here)


def tracked_files(root: str) -> list[str]:
    r = subprocess.run(["git", "-C", root, "ls-files", "-z"], capture_output=True, check=True)
    return [p for p in r.stdout.decode("utf-8", "surrogateescape").split("\0") if p]


def needs_manifest(real: str) -> str:
    """The category of a tracked file that must be in the manifest ("" when it need not be)."""
    try:
        s = sniff(real)
        size = os.path.getsize(real)
    except OSError:
        return ""
    if s["jpeg"] or s["video"] or s["ext"] in CAMERA_EXT:
        return "jpeg-or-video"
    if s["raster"]:
        return "raster"
    if s["pdf"]:
        with open(real, "rb") as f:
            return "pdf-with-pictures" if PDF_PICTURES.search(f.read(64 << 20)) else ""
    if s["archive"]:
        return "container"
    if size < (64 << 20) and carries_picture_text(real):
        return "text-with-base64-picture"
    return ""


def suggest_kind(real: str, category: str) -> str:
    if category == "raster":
        try:
            return "camera" if photo_like(real) else "diagram"
        except Exception:
            return "camera"
    if category in ("jpeg-or-video", "text-with-base64-picture"):
        return "camera"
    if category == "pdf-with-pictures":
        return "diagram"
    return "camera" if container_holds_pictures(real) else "data-not-image"


def read_manifest(path: str) -> tuple[dict[str, tuple[str, str, str]], list[str], dict]:
    rows: dict[str, tuple[str, str, str]] = {}
    problems: list[str] = []
    meta: dict = {}
    try:
        lines = open(path, encoding="utf-8").read().splitlines()
    except OSError:
        return rows, [f"{MANIFEST} is missing"], meta
    for n, line in enumerate(lines, 1):
        if line.startswith("#"):
            m = re.match(r"#\s*before-rule-commit\s+([0-9a-f]{7,40})\s*$", line)
            if m:
                meta["before_rule_commit"] = m.group(1)
            continue
        if not line.strip() or line.startswith("path\tsha256\t"):
            continue
        cols = line.split("\t")
        if len(cols) != 4 or not re.fullmatch(r"[0-9a-f]{64}", cols[1]) or cols[2] not in KINDS or not cols[3].strip():
            problems.append(f"{MANIFEST}:{n}: not `path<TAB>sha256<TAB>kind<TAB>note` with a kind of {', '.join(KINDS)} "
                            f"and a note: {line[:100]!r}")
            continue
        if cols[0] in rows:
            problems.append(f"{MANIFEST}:{n}: {cols[0]} is listed twice")
        rows[cols[0]] = (cols[1], cols[2], cols[3])
    return rows, problems, meta


def existed_at(root: str, commit: str, path: str) -> bool | None:
    """Was `path` in `commit`? None when the commit is not in this clone."""
    if subprocess.run(["git", "-C", root, "cat-file", "-e", f"{commit}^{{commit}}"], capture_output=True).returncode != 0:
        return None
    return subprocess.run(["git", "-C", root, "cat-file", "-e", f"{commit}:{path}"], capture_output=True).returncode == 0


def check_tracked(root: str, suggest_only: bool = False, out=sys.stdout) -> int:
    rows, problems, meta = read_manifest(os.path.join(root, MANIFEST))
    failures: list[tuple[str, list[str]]] = [(MANIFEST, [p]) for p in problems]
    seen: set[str] = set()
    camera_hint = False
    no_pillow = pillow_missing()
    for rel in tracked_files(root):
        if rel == MANIFEST:
            continue
        real = os.path.join(root, rel)
        if not os.path.isfile(real):
            continue
        category = needs_manifest(real)
        if not category:
            continue
        seen.add(rel)
        digest = sha256_of(real)
        row = rows.get(rel)
        if suggest_only:
            print(f"{rel}\t{digest}\t{suggest_kind(real, category)}\t", file=out)
            continue
        if row is None:
            kind = suggest_kind(real, category)
            note = "approved by the operator <date>: <where the approval is recorded>" if kind == "camera" else "<what it is>"
            failures.append((rel, [f"is a {category} and is not in {MANIFEST}. Add the line (after checking what it is):",
                                   f"    {rel}\t{digest}\t{kind}\t{note}"]))
            camera_hint = camera_hint or kind == "camera"
            continue
        want, kind, note = row
        if want != digest:
            failures.append((rel, [f"checksum differs from {MANIFEST} (a changed picture is a new one). Line:",
                                   f"    {rel}\t{digest}\t{kind}\t{note}"]))
            camera_hint = camera_hint or kind == "camera"
        if kind in FLAT_KINDS:
            if category == "pdf-with-pictures":
                pass            # a PDF's pictures are not measured: the row, and its note, is the attestation (docs/privacy.md)
            elif category != "raster":
                failures.append((rel, [f"is a {category}, not a picture a `{kind}` row can describe"]))
            elif no_pillow:
                failures.append((rel, [f"is listed as `{kind}`, which cannot be checked without Pillow (pip install pillow)"]))
            else:
                try:
                    if photo_like(real):
                        failures.append((rel, [f"is listed as `{kind}` but its content looks like a photograph or a rendered "
                                               f"camera view. If it shows a camera frame its kind is `camera`."]))
                        camera_hint = True
                except Exception as e:
                    failures.append((rel, [f"is listed as `{kind}` but could not be analysed ({type(e).__name__}: {e})"]))
        elif kind == "data-not-image" and category in ("container",) and container_holds_pictures(real):
            failures.append((rel, ["is listed as `data-not-image` but holds pictures (members or bytes of JPEG/PNG). "
                                   "A container of camera frames is `camera`, of a simulator's frames `simulator`."]))
            camera_hint = True
        elif kind == "camera":
            if note.startswith(BEFORE_RULE):
                base = meta.get("before_rule_commit")
                if base is None:
                    failures.append((rel, [f"is a `{BEFORE_RULE}` row but {MANIFEST} has no `# before-rule-commit <sha>` line"]))
                elif existed_at(root, base, rel) is False:
                    failures.append((rel, [f"is a `{BEFORE_RULE}` row but was not in the repository at {base}: a camera file "
                                           f"added after the rule needs the operator's approval note"]))
                    camera_hint = True
            elif not APPROVED_NOTE.match(note):
                failures.append((rel, ["is a `camera` row whose note starts with neither `" + BEFORE_RULE + "` nor "
                                       "`approved by the operator <date>: <where the approval is recorded>`"]))
                camera_hint = True
    if suggest_only:
        return 0
    for rel in sorted(set(rows) - seen):
        failures.append((rel, [f"is in {MANIFEST} but is not a tracked picture, video or container any more: remove the row"]))
    for rel, msgs in failures:
        print(f"image-guard: {rel}: {msgs[0]}", file=out)
        for m in msgs[1:]:
            print(m, file=out)
    if failures:
        if camera_hint:
            print(NEEDS_APPROVAL, file=out)
        print(f"image-guard: {len(failures)} problem(s); see docs/privacy.md", file=out)
        return 1
    print(f"image-guard: {len(seen)} tracked pictures, videos and containers, all listed in {MANIFEST}", file=out)
    return 0


# --- hook mode --------------------------------------------------------------------------------------------------

def deny(reason: str) -> None:
    print(json.dumps({"hookSpecificOutput": {"hookEventName": "PreToolUse", "permissionDecision": "deny",
                                             "permissionDecisionReason": f"image-egress guard: {reason}. {WHY}"}}))
    sys.exit(0)


def model_is_local() -> bool:
    from urllib.parse import urlparse as _u
    base = os.environ.get("ANTHROPIC_BASE_URL", "")
    names = " ".join(os.environ.get(k, "") for k in ("ANTHROPIC_MODEL", "ANTHROPIC_DEFAULT_SONNET_MODEL",
                                                       "ANTHROPIC_DEFAULT_OPUS_MODEL", "ANTHROPIC_DEFAULT_HAIKU_MODEL",
                                                       "ANTHROPIC_SMALL_FAST_MODEL", "CLAUDE_CODE_SUBAGENT_MODEL"))
    return bool(base) and local_host(_u(base).hostname or "") and "cloud" not in names.lower()


def approved(real: str) -> bool:
    try:
        lines = [s.strip() for s in open(APPROVED, encoding="utf-8") if s.strip() and not s.startswith("#")]
    except OSError:
        return False
    digest = None
    for s in lines:
        if s.startswith("sha256:"):
            if digest is None:
                digest = sha256_of(real)
            if s[7:].lower() == digest:
                return True
        elif s.endswith("/") and real.startswith(os.path.realpath(os.path.expanduser(s)) + "/"):
            return True
        elif real == os.path.realpath(os.path.expanduser(s)):
            return True
    return False


def in_camera_store(real: str) -> bool:
    return any(real.startswith(r) for r in CAMERA_ROOTS) or bool(CAMERA_PARTS & set(real.lower().split("/")))


def check(path: str, cwd: str, ctx: str) -> None:
    """Deny when `path` is, or carries, a camera image. ctx: read | send | push."""
    if not path or "\n" in path or len(path) > 4096:
        return
    p = os.path.expanduser(path)
    real = os.path.realpath(p if os.path.isabs(p) else os.path.join(cwd, p))
    if not os.path.isfile(real) or any(real.startswith(o) for o in OUT_OF_SCOPE):
        return
    try:
        s = sniff(real)
    except OSError:
        return
    ext, jpeg, video, raster, pdf, archive = s["ext"], s["jpeg"], s["video"], s["raster"], s["pdf"], s["archive"]
    if not (jpeg or video or raster or pdf or archive or ext in CAMERA_EXT):
        if os.path.getsize(real) < (64 << 20) and carries_picture_text(real):
            if approved(real):
                return
            deny(f"{real} carries picture bytes as text (base64)")
        return
    if approved(real):
        return
    # a simulator's frame container kept as a test fixture (pi/slam/testdata/twin/...): not a floor session
    if ext in CONTAINER_EXT and any(x.startswith(("twin", "sim")) for x in real.lower().split("/")):
        return
    if jpeg or video or ext in CAMERA_EXT:
        deny(f"{real} is a JPEG or video: a camera format")
    if raster:
        if in_camera_store(real):
            deny(f"{real} is a picture in a camera store")
        try:
            if photo_like(real):
                deny(f"{real} looks like a photograph or a rendered camera view, not a plot or diagram")
        except SystemExit:
            raise
        except ImportError:
            deny(f"{real} is a picture and Pillow is not installed, so it cannot be shown to be a plot or diagram")
        except Exception as e:                                                # cannot tell: refuse
            deny(f"{real} could not be analysed ({type(e).__name__})")
        return
    if pdf:
        with open(real, "rb") as f:
            body = f.read(64 << 20)
        if b"/DCTDecode" in body or b"/JPXDecode" in body or in_camera_store(real):
            deny(f"{real} is a PDF with photographs in it (or in a camera store)")
        return
    if archive and ctx != "read":                                             # Read cannot show a container
        parts = set(real.lower().split("/"))
        sim = any(x.startswith(("twin", "sim")) for x in parts)
        named = []
        if s["head"].startswith(b"PK\x03\x04"):
            try:
                named = [n for n in zipfile.ZipFile(real).namelist() if os.path.splitext(n)[1].lower() in CAMERA_EXT | RASTER_EXT]
            except Exception:
                named = ["?"]
        if named or (in_camera_store(real) and not sim):
            deny(f"{real} is a container of camera frames or crops")


def strings(o):
    if isinstance(o, str):
        yield o
    elif isinstance(o, dict):
        for v in o.values():
            yield from strings(v)
    elif isinstance(o, list):
        for v in o:
            yield from strings(v)


IMAGEISH = re.compile(r"\.(jpe?g|png|gif|webp|bmp|tiff?|mp4|mkv|avi|mov|mjpe?g|h26[45]|rrd|mcap|npz)\b|rover-data|lab-sessions|/recordings/|/keyframes", re.I)
RASTERISH = re.compile(r"\.(jpe?g|png|gif|webp|bmp|tiff?|mp4|mkv|avi|mov|mjpe?g)\b", re.I)


def tokens(cmd: str) -> list[str]:
    try:
        return shlex.split(cmd, comments=False, posix=True)
    except ValueError:
        return cmd.split()


def protected_lists() -> list[str]:
    return [APPROVED, *APPROVED_ALSO_PROTECTED]


def check_bash(cmd: str, cwd: str) -> None:
    if any(p in cmd or p.replace(HOME, "~") in cmd for p in protected_lists()):
        if not re.match(r"^\s*(cat|ls|wc|grep|test|\[)\b[^;&|>]*$", cmd):
            deny("the approval lists are the operator's to edit")
    toks = tokens(cmd)
    # picture bytes printed into the conversation
    if re.search(r"(^|[\s;&|(])(base64|xxd|hexdump|od|uuencode|b64encode)\b", cmd) and RASTERISH.search(cmd):
        for t in toks:
            if RASTERISH.search(t):
                check(t, cwd, "send")
    # uploads to a host that is not on the local network
    hosts = [urlparse(u).hostname or "" for u in re.findall(r"https?://[^\s'\"<>|;)]+", cmd)]
    hosts += [m.group(2) for t in toks for m in [re.match(r"^([\w.-]+@)?([A-Za-z0-9][\w.-]*):[^/\\]?", t)] if m and "://" not in t and not t.startswith(("-", "/"))]
    outside = [h for h in hosts if h and not local_host(h)]
    up_curl = re.search(r"\b(curl|wget)\b", cmd) and re.search(r"(\s-F\b|--form|\s-T\b|--upload-file|--data-binary|--data(-raw|-urlencode)?\b|\s-d\b|--post-file|--body-file)", cmd)
    up_copy = re.search(r"(^|[\s;&|(])(scp|sftp|rsync|ftp|nc|ncat)\s", cmd)
    up_cloud = re.search(r"(^|[\s;&|(])(rclone|aws|gsutil|az|s3cmd)\s", cmd)
    up_gh = re.search(r"\bgh\s+(release\s+(upload|create)|gist\s+create|api\b)", cmd)
    if IMAGEISH.search(cmd) and ((up_curl and outside) or (up_copy and outside) or up_cloud or up_gh):
        for t in toks:
            for piece in re.split(r"[=@,]", t):
                if IMAGEISH.search(piece):
                    check(piece, cwd, "send")
    # git push from a rover repository: what the commits add or change
    if re.search(r"(^|[\s;&|(])git\b[^;&|]*\bpush\b", cmd):
        d = cwd
        m = re.search(r"\bgit\s+-C\s+(\S+)", cmd) or re.search(r"(?:^|[;&]\s*)cd\s+(\S+)", cmd)
        if m and "$" not in m.group(1):
            cand = os.path.expanduser(m.group(1).strip("'\""))
            d = cand if os.path.isabs(cand) else os.path.join(cwd, cand)

        def git(*a: str) -> str:
            r = subprocess.run(["git", "-C", d, *a], capture_output=True, text=True, timeout=20)
            return r.stdout.strip() if r.returncode == 0 else ""
        top = git("rev-parse", "--show-toplevel")
        if top and any(k in git("config", "--get", "remote.origin.url") or k in top for k in PUSH_REPOS):
            base = git("merge-base", "origin/main", "HEAD")
            names = git("diff", "--name-only", "--diff-filter=AMR", f"{base}..HEAD") if base else ""
            for n in names.splitlines():
                check(os.path.join(top, n), top, "push")


def camera_rows(text: str) -> int:
    return sum(1 for line in text.splitlines() if "\tcamera\t" in line)


def check_write(tool: str, inp: dict, cwd: str) -> None:
    raw = inp.get("file_path") or inp.get("notebook_path") or ""
    target = os.path.realpath(os.path.expanduser(raw))
    if target in {os.path.realpath(p) for p in protected_lists()}:
        deny("the approval lists are the operator's to edit")
    if os.path.basename(target) == "tracked_images.tsv":
        # a new `camera` row is the operator's decision (docs/privacy.md)
        if tool == "Write":
            try:
                before = camera_rows(open(target, encoding="utf-8").read())
            except OSError:
                before = 0
            after = camera_rows(inp.get("content") or "")
        else:
            before, after = camera_rows(inp.get("old_string") or ""), camera_rows(inp.get("new_string") or "")
        if after > before:
            deny("a new `camera` row in tracked_images.tsv needs the operator's approval; do not add one yourself")


def hook_main() -> None:
    risky = False
    try:
        ev = json.load(sys.stdin)
        tool, inp, cwd = ev.get("tool_name", ""), ev.get("tool_input") or {}, ev.get("cwd") or os.getcwd()
        if model_is_local():
            return
        if tool in ("Write", "Edit", "NotebookEdit"):
            check_write(tool, inp, cwd)
            return
        if tool == "Read":
            risky = os.path.splitext(inp.get("file_path", ""))[1].lower() in CAMERA_EXT | RASTER_EXT | {".pdf"}
            check(inp.get("file_path", ""), cwd, "read")
        elif tool == "SendUserFile":
            risky = True
            for f in inp.get("files") or []:
                check(f, cwd, "send")
        elif tool == "Bash":
            check_bash(inp.get("command", ""), cwd)
        elif tool.startswith("mcp__"):
            for s in strings(inp):
                if len(s) > 256 and B64_PICTURE.search(s.encode("utf-8", "replace")):
                    deny(f"the call to {tool} carries picture bytes")
                if len(s) < 4096 and ("/" in s or "~" in s):
                    risky = True
                    check(s, cwd, "send")
                    risky = False
    except SystemExit:
        raise
    except Exception as e:
        if risky:
            deny(f"the guard failed on a call that may carry a picture ({type(e).__name__}: {e})")


def main(argv: list[str]) -> int:
    if not argv:
        hook_main()
        return 0
    if argv == ["--check-tracked"]:
        return check_tracked(repo_root())
    if argv == ["--suggest"]:
        return check_tracked(repo_root(), suggest_only=True)
    print(__doc__, file=sys.stderr)
    return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
