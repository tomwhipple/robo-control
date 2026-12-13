# Camera images stay on the local network

The owner, 2026-12-11: "make sure that no images are leaving my local network without my approval." What he meant:
"that's video images from these floor sessions. Diagrams in design documents may continue to go to github." and
"analyizing images on a local model (hosted on Mira/Mac) is OK."

This document is the rule, what enforces it in this repository, how the owner approves an exception, and what
nothing enforces. The rover side is [rover-bot's privacy.md](https://github.com/tomwhipple/rover-bot/blob/main/docs/privacy.md).
Both repositories are public: a commit pushed to either, on any branch, has left the network.

## What counts as a camera image

A frame, a video, a keyframe or a crop from a floor session of a real robot: a JPEG, an MJPEG or video file, a picture inside
a container (`.zip`, `.npz`, `.bin`, `.tar`, `.gz`, `.rrd`, `.mcap`, `.raw`), a picture written as base64 in a text file, a PDF
with embedded photographs, and a screenshot that shows one (the console's camera view, a map with keyframe thumbnails).

What does not count: diagrams, plots and maps drawn by code (flat colour, thin lines), CAD renders, screenshots of the
console on the simulated twin or the fake room, simulator data. The guard tells them apart by content, not by name
(`photo_like()` in `tools/image_guard.py`: a photograph has many tiles with more than 300 distinct colours; a drawing has few).

## What is enforced, and where

| Where | Rule | By | Proved by |
|---|---|---|---|
| Every model request that carries a picture: the labeller's label and pair calls (`robo/labeller/ollama.py`), the same-item judge (`robo/labeller/judge.py`), the director's map picture and a question's camera frames, map and keyframes (`robo/director/ollama.py`), `tools/labeller_replay.py` (through the labeller's client), `tools/director_stage_run.py` (through the director's client) | The endpoint's host is local (loopback, private, link-local, Tailscale `100.64.0.0/10`, `localhost`, `.local`, `.lan`, `.ts.net`) or approved, **and** Ollama serves the model itself: `/api/show` has no `remote_host` or `remote_model` and the name has no `cloud`. Otherwise `PicturesRefused` before any request; no verdict (Ollama does not answer `/api/show`) is a model error and no picture is sent. | `robo/egress.py`, called from `guard_pictures` | `tests/test_egress.py`, `tests/test_labeller_service.py`, `tests/test_director_service.py` |
| A question to the director (`map/ask`, `robo/director/service.py` `answer_question`) | Same two checks before a single frame is fetched (a refusal is the answer's `error`, no camera is read), and again on the request itself. The reply (`DirectorAnswer`) carries text and the frames' names and times, never picture bytes, and the pictures are kept in memory only for the request. | `robo/egress.py` | `tests/test_director_questions.py` |
| `tools/floor_opinion_ask.py` | Same two checks, at start-up and before each request | `robo/egress.py` | `tests/test_egress.py` covers the checks it calls |
| `python -m robo.agent.chat --images` | Same two checks on the endpoint behind `--base-url`; when they fail, or the endpoint is not an Ollama that can answer `/api/show`, the run goes on with text and says why | `robo/agent/chat.py` | `tests/test_egress.py` |
| The agent's MCP server (`robo/agent/mcp.py`, `get_camera_frame`) | Returns no picture bytes, only a text line saying a picture exists, unless the approval file has the line `mcp-client-images` (or `robo.agent.chat` started the server for a local model it verified). The client may be a hosted model. | `robo/agent/interface.py` | `tests/test_agent.py` |
| The labeller and director services | At start-up one log line: endpoint, model, `local: yes` (or why not). The labeller, on a refusal, publishes status `pictures_not_sent` with the reason and a session note, drops the keyframe and keeps running; the director's request fails and the run goes on on the robot's own rule. | `robo/labeller/service.py`, `robo/director/service.py` | `tests/test_labeller_service.py`, `tests/test_director_service.py` |
| Tracked files | Every tracked picture, video, PDF with pictures, container of frames and text carrying a base64 picture is a row of `tools/tracked_images.tsv` (path, sha256, kind, note). An unlisted file, a checksum mismatch, a `diagram`/`plot`/`map` whose content looks like a photograph, a `data-not-image` container that holds pictures, a stale row, and a `camera` row without `before-rule 2026-12-11` (for a file that was in the repository when the rule was made) or `approved by the operator <date>: <where the approval is recorded>` all fail. | `make image-guard` (`tools/image_guard.py --check-tracked`), part of `make prepush`, so of the pre-push hook | `tests/test_image_guard.py` |
| Claude Code sessions in this repository | A project hook (`.claude/settings.json`) runs `tools/image_guard.py` before Read, SendUserFile, Bash, Write, Edit, NotebookEdit and MCP calls. For a session whose model is in the cloud it refuses to read a camera image, to send one, to base64 or upload one, to push commits that add one, to write the approval lists, and to add a `camera` row to the manifest. A session whose model is served on the local network is not restricted. On the lab server the same hook also runs from the user settings (`~/.claude/hooks/image_egress_guard.py`). | `tools/image_guard.py` (hook mode) | `tests/test_image_guard.py` |

Request sizes and rates do not matter to the guard; it decides before the request is made. A verdict is kept for the process
per (endpoint, model); a model that is replaced under the same name needs a restart.

## How the owner approves

Only the owner writes these files; the code only reads them, and no make target or test writes the real ones.

- `~/.config/robo-control/image-egress-approved`, one line each, `#` starts a comment:

      host <name-or-ip>      pictures may be sent to this host (a model endpoint that is not on the local network)
      mcp-client-images      the agent's MCP server may hand camera pictures to its client

  A host is approved by its spelling; no name is resolved. A cloud-forwarded model stays refused even on an approved host.
  For tests, `ROBO_IMAGE_EGRESS_APPROVED_FILE` names another file.
- `~/.config/image-egress/approved` (the Claude hook): an absolute path, a directory prefix ending in `/`, or `sha256:<hex>`
  per line; the file or directory is then not refused by the hook.
- A camera file in the repository: the owner adds the `camera` row with note
  `approved by the operator <date>: <where the approval is recorded>` (an issue comment, say). Nobody else does.

## What is not enforced

- A script someone writes that uploads a file, or any program that opens a network connection of its own. The guard covers the
  paths in the table, not what a person or an agent can code.
- A session whose model is in the cloud that does something the hook does not recognise (a shell command that copies bytes in a
  way it does not parse, a tool that reads a path it was not told). The shell part of the hook is best effort.
- A session on a machine where the project hook has not been trusted or `python3` is missing (the hook then does not run).
  Without Pillow a raster that is not in a camera store is refused, not passed.
- The environment variable `ROBO_AGENT_CLIENT_MODEL_IS_LOCAL=1` is how `robo.agent.chat` tells the agent server its client is
  local; any process that sets it for the server it starts can get pictures out.
- An endpoint that is not an Ollama (llama.cpp, LM Studio, vLLM) cannot answer `/api/show`, so the labeller, judge and
  director refuse it (no verdict) and `robo.agent.chat` shows it no pictures.
- A local endpoint that itself forwards to the Internet without Ollama's `remote_host` field (a proxy or a tunnel in front of
  Ollama): the host is local by its spelling and the model looks local.
- Pictures already in the repository's history, and in the public copies of it. The files in `tools/tracked_images.tsv` marked
  `before-rule 2026-12-11` were public when the rule was made; what happens to them is the owner's decision. Removing a file
  from the tree does not remove it from history.
- The lab server's keyframe mirror (`python -m robo.keyframes`, port 7453) and map server (`robo/maps/server.py`) serve
  keyframe pictures over HTTP and bind `0.0.0.0` by default (`ROBO_KEYFRAME_HOST`): anything that can route to the lab server can
  read them. The logger's file service hands session video to any client of the bus. Both rely on the network being the
  owner's, not on a check.
- A PDF's pictures are not measured: a `diagram` row for a PDF is the author's statement, not a test result.
- Pictures in other repositories or on other machines (the biped's and the camera watcher's own trees are out of scope of the
  hook).
- The Rerun viewer, the console and the logger show and store pictures on the machine they run on; they open no connection
  to a host off the network, but nothing here checks that they never do.
