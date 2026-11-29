# Lab server

*The services the lab server runs for the lab (plan.md §2, Phase 7). The lab server is `mira`
(LAN `192.168.2.5`); each service is a `systemd --user` unit of the `claw` user (lingering, so it runs
without a login), started from the main checkout `~/code/robo-control`.*

## Logger service

One logger, always running, records the lab's bus namespace (`robo`) into `~/lab-sessions/robo` on the
lab server ([recording.md](recording.md#the-lab-logger-service) says how launchers use it).

| | |
|---|---|
| unit | `robo-logger@robo.service` (template `lab/systemd/robo-logger@.service`; the instance name is the bus namespace) |
| command | `.venv/bin/python -m robo.logger --service --dir ~/lab-sessions/robo` |
| sessions | `~/lab-sessions/<namespace>/` on the lab server (the root disk; not in git, not cleaned up by anything) |
| bus | `ROBO_NS=robo`, peer mode, multicast scouting on, listening on `tcp/[::]:7448` (`~/.config/robo-control/logger-robo.env`) |
| publishes | `robo/session/state` (1 Hz) and, on a write failure, a `session/note`; never a command |
| logs | `journalctl --user -u robo-logger@robo` |

**Install or reinstall** (in the main checkout, as `claw` on the lab server):

```
cd ~/code/robo-control && make lab-logger-install         # LAB_NS=robo LAB_PORT=7448 LAB_SESSIONS=~/lab-sessions
```

It writes the unit into `~/.config/systemd/user/`, enables it and restarts it. `make lab-logger-status` shows the
unit and asks the bus whether the service answers (`python -m robo.logger.service`, exit 0 and one JSON line).
`make lab-logger-uninstall` stops and disables it; the sessions stay.

**After a merge to `main`** that touches the logger or the schema:
`git -C ~/code/robo-control pull --ff-only && systemctl --user restart robo-logger@robo`. The unit rebuilds the
message classes before it starts (`make proto`); a changed `requirements.txt` needs `make venv` first. A restart
finalises the open session; the next activity starts a new one. Each manifest records the commit the logger ran
from (`schema.git_commit`) and which logger wrote it (`logger`).

**Another namespace.** `make lab-logger-install LAB_NS=robo_dev_x LAB_PORT=0` runs a second instance for a
development namespace (`~/lab-sessions/robo_dev_x`); remove it with `make lab-logger-uninstall LAB_NS=robo_dev_x`.

### Reaching it from another machine

A console on the lab network (the Mac) needs nothing configured: its launcher and the service find each other by
Zenoh multicast scouting (UDP `224.0.0.224:7446`) and link directly over TCP, and the service links to every
robot's adapter the same way. Check from that machine, in the main checkout:

```
make lab-logger-status          # the systemctl part fails off the lab server; the bus check is what counts
```

Where multicast does not get through (another subnet, a VPN), give the service's endpoint as well:
`ROBO_ZENOH_CONNECT=tcp/192.168.2.5:7448 make console ROBOT=rover SIM=0`. Zenoh's gossip then links the console
to the robots the service knows.

**Firewall.** The lab server's host firewall is off (`ufw` disabled, no `nftables` ruleset service; Docker's
rules only cover forwarded traffic), so TCP 7448 and UDP 7446 need nothing opened. If a firewall is ever
enabled, both must be allowed from the lab LAN (`sudo ufw allow from 192.168.2.0/24 to any port 7448 proto tcp`
and `... port 7446 proto udp`).
