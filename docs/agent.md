# Agent interface

*How an AI agent sees and drives the robots: an MCP server over the bus (`robo/agent/`). The control
rules it obeys are [interfaces.md](interfaces.md) §2; the requirements behind them are
[requirements.md](../requirements.md), Safety and authority and Agent interface.*

The agent interface is a [Model Context Protocol](https://modelcontextprotocol.io) server on stdio. Any
MCP client starts it as a child process and calls its tools: Claude Code with a hosted model, or a local
model through `robo.agent.chat` or any other MCP-capable client. It needs no console: it joins the bus
itself, as a console would, with the agent role.

## Tools

| Tool | What it does | Commands the robot |
|---|---|---|
| `list_robots` | Robots on the bus: id, kind, simulated or real, host, cameras, control holder, whether this agent may drive it | no |
| `read_state` | One robot's latest `State` (mode, flags, sensors, actuators, pack, at HOME), control, events of the last 60 s | no |
| `get_camera_frame` | One of the robot's cameras (`Info.cameras`): a text line saying a picture exists and its size; the JPEG itself, as an MCP image, only when the operator approved it ([privacy.md](privacy.md)) | no |
| `drive` | The robot's intent channels for `seconds` (at most 10), then motion zero and RELEASE: the rover's `linear`, `angular` (and optionally `pan`); any robot's, by name, in `channels` (the biped's `vx`, `vy`, `wz`, `crouch`); never `arm` | yes |
| `stop` | STOP one robot (published on its key even if it has not answered), or every robot on the bus | stop only |
| `query_session` | The logger's state and recent sessions; or one session's label, span, robots, notes and event counts | no |

Every result ends with the recording state: recording, paused (the logger is idle and resumes on the next
command) or **not recorded** (no logger on the bus). Results carry the same data as `structuredContent`.

The server does not return camera pictures unless the operator's approval file has the line
`mcp-client-images` ([privacy.md](privacy.md)): the client may be a hosted model, and a camera frame it looks at
leaves the local network. `robo.agent.chat --images` is the exception for a model it has checked to be local.

## Its rules

The adapter enforces the lease (a human pre-empts an agent; an agent cannot take control from a human;
STOP from anyone latches; [interfaces.md](interfaces.md) §2), and the agent's `Controller`
(`robo/controller.py`) streams Intents at 20 Hz with the re-arm rule, as a console's does. On top of
those, the agent interface:

| Rule | How |
|---|---|
| Moves only during a call, for a bounded time | `drive` takes control, streams the command for `seconds` (≤ `--max-seconds`, ≤ 10), sends one zero Intent and RELEASEs. Between calls it holds nothing. |
| Never commands a robot someone else holds | It reads `ControlState` first and does not send a TAKE while anyone holds control; a human is never asked to give way. |
| A human pre-empts it within one command period | The adapter stops relaying its Intents at the human's grant; its drive loop sees the new holder before its next Intent (50 ms), ends the call (`PRE-EMPTED`), and neither re-takes nor releases. |
| Honours STOP from anyone | A latched STOP ends the drive. While another's STOP is latched, `drive` refuses without sending anything: a person clears it by taking control in a console (and releasing it). A STOP that arrives while the agent's TAKE is on its way (the TAKE would clear it) is latched again at once. Only a STOP the agent sent itself (`stop`) is cleared by its next drive. |
| Real robots are read-only by default | A robot whose `Info.simulated` is false can be listed, read, watched and stopped, but `drive` refuses unless the server was started with `--allow-real`. |
| Never arms a robot | Arming a walking robot is a person's deliberate act, made by someone looking at it: the console's ARM button ([console.md](console.md)). A `drive` naming the `arm` channel is refused without sending anything, and the agent's `Controller` cannot set it (it is a human-only setpoint, `Controller.set_arm`). On a robot with an `arm` channel ([interfaces.md](interfaces.md) §3), `drive` refuses unless the robot is armed (`ARMED` in `State.flags`) and `STAND` or `LIVE`: a benched robot (`BENCH`), and a limp one (`RELAX`, whose torque a command would put back on) wait for a person. A take starts the `arm` setpoint from the robot's own state, so the agent's Intents carry `arm` 1 and never make an edge; when the agent lets go the robot stands, still armed. |
| Ends on anything unfit | No State for 0.5 s, `NO_LINK`, `LOW_PACK` or an unknown mode ends the drive; on a robot that arms, also the robot benching itself (a fall, a refusal: `BENCH`) or any mode but `STAND` and `LIVE`. The firmware's `SLOWED` flag does not: it caps forward speed by range and never refuses motion, so a drive runs its time, and when to stop is the agent's own rule (keep drives short and read the range between them). |
| Caps | Each motion channel is capped at `--speed` (0.5) of its range, the turn channel (`angular`, `wz`) at `--turn` (0.6), never above 0.6: the rover's `|linear|` ≤ 0.5, `|angular|` ≤ 0.6; the biped's `vx` within −0.2..0.35 m/s, `vy` ±0.125 m/s, `wz` ±0.6 rad/s. A position channel (`pan`, `crouch`) is clamped to its range. The result says when a command was capped. Limits stay in firmware. |
| Cancel and exit | An MCP `notifications/cancelled` for a running `drive` ends it at once. When the client goes away (end of stdin, SIGTERM) a running drive ends and control is released; a robot it does not hold gets nothing. |
| Logged on the bus | Every tool call is a `Note` on `<ns>/session/note`, author `agent:<label>` (a drive: one when it starts, one with the outcome), so a session shows each call beside the telemetry. The label is the MCP client's name (`claude-code (MCP)`) unless `--label`; it is also the control holder's label a console shows. |

## Which bus

One bus session per server, in one namespace:

| Option | Bus |
|---|---|
| `--sim` | The running simulator from the registry ([interfaces.md](interfaces.md) §1), in this checkout's namespace (`robo` in the main checkout, `robo_dev_<name>` in a worktree, `ROBO_NS` if set), so a development checkout never drives what the main checkout runs. It attaches at the first tool call and re-attaches when the simulator is restarted, so the server can be registered before any simulator runs. `--robot ID` / `--sim-pid PID` choose among several. |
| (none) | The `ROBO_*` environment, as a console: on the lab network, multicast scouting finds the real robots. |
| `--endpoint tcp/host:port --namespace NS` | That bus, scouting off. |

The robot description (for its command channels) is the simulator's, else the robot repo's from
`robots.json`; `--description robot.json` overrides. A robot without one can be read and stopped, not
driven.

## Registering it

**Claude Code** (hosted model): register the launcher, which sets up the checkout's Python path and runs
`python -m robo.agent` with the main checkout's venv:

    claude mcp add robo -- ~/code/robo-control/tools/robo-agent --sim

Add `-s user` to have it in every project. Start a simulator (`make console ROBOT=rover`), then ask, for
example, "Drive the rover to about a metre from the wall ahead of it." `/mcp` in Claude Code shows the
server and its tools. A second registration for the lab network, read-only for real robots:

    claude mcp add robo-lab -- ~/code/robo-control/tools/robo-agent

(add `--allow-real` after `robo-agent` only for a session that is meant to drive a real robot, with
someone at a console who can take control or STOP).

**A local model.** `robo.agent.chat` connects any model served behind an OpenAI-compatible Chat
Completions endpoint (Ollama, llama.cpp's `llama-server`, LM Studio, vLLM) to the server; the model must
support tool calls:

    make agent-chat MODEL=qwen3.5:ctx96k PROMPT="Drive the rover to about a metre from the wall ahead."
    # = python -m robo.agent.chat --base-url http://localhost:11434/v1 --model qwen3.5:ctx96k "<prompt>" -- --sim

`BASE_URL=` points it elsewhere (another machine's Ollama: `http://<host>:11434/v1`); `--images` shows
camera frames to a vision model, only when the endpoint is on the local network (or approved) and Ollama serves
the model itself, not as a forwarder to a cloud (otherwise it says why and goes on with text); the key for an endpoint that needs one comes from `$OPENAI_API_KEY`.
The tool calls and their results are printed on stderr, the model's answer on stdout. Any other MCP
client that runs local models takes the same server, as a stdio server with command
`~/code/robo-control/tools/robo-agent` and arguments `["--sim"]`; in the common JSON form:

```json
{"mcpServers": {"robo": {"command": "/home/<you>/code/robo-control/tools/robo-agent", "args": ["--sim"]}}}
```

## Protocol

MCP's stdio transport: newline-delimited JSON-RPC 2.0 on stdin/stdout, logs on stderr
(`robo/agent/mcp.py`). The server negotiates protocol versions 2025-11-25, 2025-06-18, 2025-03-26 and
2024-11-05, offers the `tools` capability only, and answers `initialize`, `ping`, `tools/list` and
`tools/call`; batches (2025-03-26) are answered as a batch. Each call runs on its own thread, so `stop`
is answered while a `drive` runs. Bad arguments come back as a tool error (`isError`), an unknown tool
or method as a JSON-RPC error. It is written on the standard library rather than the MCP Python SDK:
the tools-only server part of the protocol is about two hundred lines, and the SDK would bring a
dependency tree (pydantic, anyio, starlette, httpx, ...) into the reviewed environment for it.
`robo/agent/client.py` is the matching minimal client, used by the tests and by `robo.agent.chat`.

## Tests

- `tests/test_agent.py` (`make pytest`): the protocol (handshake, version fallback, errors, batches,
  cancellation), and every rule above on the wire against the fake adapter: what the adapter receives
  (takes, intents, stops, releases) and relays, including a human take mid-drive (no agent Intent relayed
  after the grant, at most the one already in flight received within one command period, no re-take), STOP
  from a bystander and from the agent, real robots with and without `--allow-real`, cancellation and
  shutdown; the server as a process over stdio; and `robo.agent.chat` against a scripted stand-in for a
  model server.
- `tests/test_agent_sim.py` (`make pytest`): the rover's simulated stack with the logger. A scripted MCP
  client starts `python -m robo.agent --sim` and drives the twin in short steps,
  reading the range sensor between them, to the described target "stop facing the east wall, 100 to
  130 cm from it" (checked against the twin's true pose); then a test console takes control in the middle
  of a drive and pre-empts it within one command period, the twin follows the console, the agent's next
  drive is refused without a TAKE, and the session's notes show the agent's tool calls. It runs in turn with
  `test_launch.py` (one simulated stack from pytest at a time).
