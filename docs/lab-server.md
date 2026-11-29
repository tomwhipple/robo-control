# Lab server

*The services the lab server runs for the lab (plan.md §2, Phase 7). The lab server is `mira` (LAN
`192.168.2.5`). Each service is a `systemd --user` unit of the `claw` user (lingering is on, so they run without a
login), templated in `lab/systemd/` and run from the main checkout `~/code/robo-control` and its venv, never from a
worktree.*

| Unit | Does | Docs |
|---|---|---|
| `robo-logger@robo.service` | records the lab bus into `~/lab-sessions/robo` | below |
| `robo-cam-relay.service`, `robo-bench-video@robo.service` | the bench cameras, recorded with the session | [recording.md](recording.md#bench-cameras-lab-server) |

**Install, or reinstall after a change to the code or the units**, as `claw` on the lab server:

```
cd ~/code/robo-control && git pull --ff-only && make lab-services
```

`make lab-services` (`tools/lab_services.py install`) fills in the paths, writes every unit into
`~/.config/systemd/user/`, enables them and restarts them. `tools/lab_services.py status` shows them;
`uninstall` stops, disables and removes them (recorded sessions stay). Each unit rebuilds the message classes
before it starts (`make proto`), so after a pull `systemctl --user restart <unit>` is enough unless
`requirements.txt` changed (`make venv`). Logs: `journalctl --user -u <unit>`.

## Logger service

One logger, always running, records the lab's bus namespace; a launcher that finds it on its bus starts no logger
of its own ([recording.md](recording.md#the-lab-logger-service)).

| | |
|---|---|
| command | `.venv/bin/python -m robo.logger --service --dir ~/lab-sessions/robo` |
| sessions | `~/lab-sessions/<namespace>/<session>/` on the lab server's root disk; nothing deletes them |
| bus | `ROBO_NS=robo`, peer mode, multicast scouting on, listening on `tcp/[::]:7448` |
| publishes | `robo/session/state` (1 Hz) and, when a write fails, a `session/note`; never a command |
| check | `python -m robo.logger.service` (from any machine on the bus): one JSON line and exit 0 when it answers, exit 3 when not |

A restart finalises the open session; the next activity starts a new one. Each manifest records the commit the
logger ran from (`schema.git_commit`) and which logger wrote it (`logger: {host, pid, service}`).

**Another namespace** (a development or test bus): `systemctl --user start robo-logger@<ns>` once
`~/.config/robo-control/logger-<ns>.env` holds `ROBO_ZENOH_LISTEN=tcp/[::]:0` (the lab instance owns 7448). It
writes `~/lab-sessions/<ns>`. Stop it with `systemctl --user stop robo-logger@<ns>`.

### Reaching it from another machine

A console on the lab network (the Mac) needs nothing configured. Its launcher and the service find each other by
Zenoh multicast scouting (UDP `224.0.0.224:7446`) and link directly over TCP; the service links to every robot's
adapter the same way. To check from that machine, in its main checkout:

```
PYTHONPATH=.:build/gen/py .venv/bin/python -m robo.logger.service     # {"host": "mira", ...}, exit 0
```

Where multicast does not get through (another subnet, a VPN), give the service's endpoint too:
`ROBO_ZENOH_CONNECT=tcp/192.168.2.5:7448 make console ROBOT=rover SIM=0`; Zenoh's gossip then links the console to
the robots the service knows.

**Firewall.** The lab server's host firewall is off (`ufw` disabled, no `nftables` service; Docker's rules only
cover forwarded traffic), so TCP 7448 and UDP 7446 need nothing opened. If a firewall is ever turned on, both must
be allowed from the lab LAN: `sudo ufw allow from 192.168.2.0/24 to any port 7448 proto tcp` and the same for
`port 7446 proto udp`.
