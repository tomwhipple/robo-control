# Console

One native window per connection, each its own process (`python -m robo.console --robot <id> --description
<robot.json>`), started by `make console ROBOT=<id>` (its local simulation; `SIM=0` the real robot) or from
another window's **New Connection…**. A window is attached to one robot for its whole life: its bus session
comes from the environment it was started with ([interfaces.md](interfaces.md) §1). The controller rules it
follows are in [interfaces.md](interfaces.md) §2 and live in `robo/controller.py`, which the agent interface
uses too.

`python -m robo.console` with no robot (and `make console` with no `ROBOT`) opens the New Connection dialog
first; choosing an entry opens that window and the chooser exits once it is up; Cancel exits (0).
`--new-connection` opens a window with its New Connection dialog already showing.

`make install`, in the main checkout, installs the console as an application that runs that checkout
(`robo/console/install.py`; `make uninstall` removes it). On macOS it is `/Applications/Robo Control.app`
(`APPS=dir` elsewhere): opening it brings the checkout's venv and message classes up to date
(`make venv proto`) and opens the New Connection dialog, as `make console` does; its output goes to
`~/Library/Logs/Robo Control.log`, and a failure to start shows an alert. On Linux it is a desktop menu
entry (XDG: `robo-control.desktop` and its icon under `$XDG_DATA_HOME`, the launcher
`~/.local/bin/robo-control`), logging to `$XDG_STATE_HOME/robo-control/launch.log`. The launcher keeps the
PATH `make install` ran with, so `make`, `uv` and `protoc` resolve as in that terminal; install again after
moving the checkout.

Every console window (the chooser and the external-cameras window too) carries the robot-head icon
(`robo/console/assets/icon.svg`). On macOS they also run as the application **Robo Control** in the menu
bar, Cmd-Tab, the Dock and Activity Monitor. macOS names a process after the app bundle its executable lies
in, so the window process re-executes itself (same pid, arguments and environment) through
`build/Robo Control.app` of its own checkout, whose executable is a symlink to the venv's Python
(`robo/console/app_bundle.py`; built or refreshed on demand, `python -m robo.console.app_bundle` rebuilds
it). `ROBO_NO_BUNDLE_RENAME=1` turns this off and the application is named Python again.

![The console icon at 256, 128, 64, 32 and 16 px](img/app-icon.png)

## Safety bar

Always visible above the tabs:

| Item | Shows |
|---|---|
| Robot | name, id and kind; **SIM** when `Info.simulated` |
| State | `State.mode` (green moving, grey idle, red low pack / no link; the biped: grey `BENCH`, blue `STAND`, green `LIVE`, amber `RELAX` and `VLAND`, red `ESTOP`, `VSAFE` and `FALLEN`; the tooltip says what the mode means); **NO DATA** after 1 s without a State; **AT HOME** below it while `State.at_home` |
| Control | who holds control (**You**, another console or an agent, or Free), role and since when; TAKE CONTROL / RELEASE |
| Link | time since the last State: green < 250 ms, amber < 1 s, red beyond |
| Pack | pack voltage and a bar from the description's `min_v` to `max_v`; red below `min_v` |
| Flags | active `State.flags` as pills: red for a fault or a refusal (`LOW_PACK`, `ESTOP`, `SERVO_ERR`, `NO_BOARD`, `NO_CAL`, `BATT_SAFE`, `DISARMED_FALL`, `DISARMED_FLAIL`, `RAIL_DOWN`, a failed home's verdict, `REFUSED_*`), amber for a limit acting or a passing state (`SLOWED`, the firmware capping forward speed by range; `BATT_WARN`, `BATT_LANDING`, `STOPPED`, `HOMING`, `HOME_PENDING`), the rest grey. Not shown: what another item already says (`MOVING`, `ARMED`) and the biped's routine ones (`RUN`, `CAL_OK`, `ACCEPTED`, `PWR_LITE`, `PWR_SERVO_EN`, `PWR_RAIL_VALID`). Worst first; when they do not all fit, a "+n" pill counts the rest (below) |
| Gamepad | the game controller bound to this window and *driving* while a stick is out of its deadzone, else *idle*; **UNPLUGGED** if it went away |
| Recording | **REC**, *idle — not recording*, or **NO LOGGER** after 3 s without a `SessionState` (nothing is blocked) |
| ARM / DISARM | only for a robot with an `arm` channel (the biped; [interfaces.md](interfaces.md) §3), amber, left of HOME and apart from the other items. Above the button, the robot's own word: **ARMED** (green, `ARMED` in `State.flags`), **ARMING…** (asked, not yet confirmed), **BENCHED**, or **NO DATA**; the button says ARM while the robot is not armed and DISARM while it is. ARM sets the `arm` channel to 1 (the robot stands, then walks on the motion inputs), DISARM to 0 (it benches). Enabled only while this window holds control and no stop is latched, and after a take only once the robot's first State since the grant has come and its adapter has recorded the arm value that State set (until then the console sends no arm value at all; the tooltip says it is waiting); its tooltip says why not, the robot's mode and the last bench reason. Should the robot ever show ARMED for 2 s while this window's last word to its adapter was 0, DISARM sends STOP. This button is the only way to arm: no key and no pad button does, and an agent never does. When the robot benches itself (a fall, a refused arm, arm silence), a dismissable amber strip says so with the reason (`BENCHED` / `BENCH_REASON`); ARM again re-arms, as a fresh 0→1 edge |
| HOME | sends `Home` ([interfaces.md](interfaces.md) §2): motion stops and every position channel returns to its home value (the rover: wheels stopped, pan at 0, straight ahead; the biped: a servo reset, benched, `crouch` 1, `arm` 0, which takes up to 20 s). Teal, smaller than STOP and to its left. Enabled only while this window holds control and no stop is latched; its tooltip says why when it is not. The biped's adapter refuses a Home in the second after a STOP (`HOME_DENIED`, in Events) |
| STOP | sends `Stop` (three times, 50 ms apart) whether or not this window holds control; the largest control, right-most |

Strips below the bar: **STOPPED — take control to resume** while a stop is latched; a warning when another
controller took control from this window; a warning when the bound pad is unplugged; a notice when the
console recorded an internal error (it stopped and released first); the progress, or the failure and its
reason, of a window this one is opening after its New Connection dialog was closed.

## Menu

**File** (the native menu bar on macOS): **New Connection…** (⌘N; Ctrl+N elsewhere), **Lab Cameras** (⌘L;
Ctrl+L) and **Close Window** (⌘W). ⌘N and ⌘L work from every tab and in text fields, as everywhere on the
platform; they are never driving keys. **Lab Cameras** opens the [external cameras](#external-cameras)
window inside this console's process, one per console window: a second ⌘L raises it, ⌘W closes it, and
it closes with the console. It reads `cameras.json` afresh each time it opens, only views, and sends
nothing to the robot.

## Tabs

- **Current state.** A schematic drawn from the description's `geometry` (for `diff_drive`: chassis,
  wheels with commanded (dashed outline) and applied (filled) bars, pan direction as a cone with the
  commanded direction dashed, the range beam with the dashed arc of the firmware's slow zone (`Info.limits`
  `slow_cm` and `creep_cm`, else the description's geometry; a legend entry beside "applied" and "commanded"
  says "forward slows inside N cm, creeps inside M cm"), drawn solid and tagged `SLOWED` on the reading while
  the firmware caps; nothing is drawn when nothing says where the zone is; where the range sensor rides on the mast
  (`"range_on": "pan"`), the beam turns with the pan and the last return seen at each pan angle is drawn
  where it is in the robot's frame, fading over a minute and cleared when a wheel turns; a time-of-flight sensor on
  the pan head as a small board where it sits beside the pan axis, with its newest frame as a fan of rays: *The range
  sensor's zones* below); a table of every
  actuator (commanded / applied / measured) and of every sensor that is there (*A sensor that is not there* below: the
  beam, the slow zone and the table's row come with the sensor's first real reading), loop time and deadline misses, and the console's
  own command tick (mean and worst interval over the last 5 s; amber when a tick ran late, red when one
  took three periods). Right: the robot's
  cameras from `Info.cameras` (MJPEG), one large and one inset, stacked or single, with frame age and the
  range overlaid ("RANGE  150 cm", "RANGE  no echo" in the muted colour, once the range sensor has given a real echo).
  Under the tables, once a time-of-flight frame has been heard, that sensor's status line (*The range sensor's zones*
  below). Other kinds register their own schematic (`robo/console/schematic`); an unknown kind gets
  one bar per actuator. **The biped** (`biped`): the robot posed by its measured joint angles
  (`robo/console/schematic/biped.py`), in the torso's frame, twice: a front view (the robot's right on the left) and
  a side view facing right, with the right limbs in front. The chain, axes and signs are the biped's own (hip yaw,
  roll and pitch, knee, ankle pitch and roll down each leg; shoulder and elbow; neck yaw; all zeros is standing
  straight with the arms down), the segment lengths the description's `geometry` ([interfaces.md](interfaces.md) §3),
  and the scale is fixed, so the figure moves but does not change size. Right limbs are light, left ones darker. Each
  joint is a dot: green, amber within 2 % of its range of a stop, red with a ring when `State` says the joint is not
  active (a servo fault), hollow grey when the State carries no measured angle for it (it is then drawn at zero);
  pointing at a dot names the joint, its angle and its range. With no measured angle at all the figure is faint and
  a line says it is not the robot's pose. Arms and a head are drawn only for a robot whose description has their
  joints; a joint the figure has no place for is named under it with its angle. The torso's tilt is not in the
  figure:
  the attitude from `up_x/up_y/up_z` as a tilt dial (a ring every 15°, the 45° fall angle dashed red, the
  dot green, amber past 20°, red past 45°); pack, servo rail and servo bus voltages against the
  description's power range and the battery guard's level (OK, WARN, LANDING, SAFE); the faulted joints
  named; the link state and ARMED / BENCHED at the top right. What the robot does not report is left out
  (no attitude without `up_x/up_y/up_z`). Its actuator table shows the measured angle only (the link
  carries no joint commands), and shows 7 rows at a time, scrolling.
- **Map, the Mapper strip** (docs/interfaces.md §10). Above the picture: *Explore* and *Stop* (the robot's mapper
  explores the room by itself and ends the run the orderly way; the red STOP is still the emergency stop), the
  status line (state, activity, frontiers left, time of the limit), the limits (time, speed, an optional box
  `x0 y0 x1 y1` in map metres, a field the width of four numbers, empty at start and never filled in from a status;
  **empty means no box** (the whole map is the limit, nothing is sent and nothing drawn; the status says "no box (the whole map)",
  robo-control#172);
  a box you type is kept exactly and the robot must stand in it: if it does not the refusal says where the robot is, the
  box, and to clear the box or give one that holds it, and it is shown whole under the strip; the *Explore box* tick of the
  Layers panel (on) draws the box in force during a run, and the typed box while idle, as a thin dashed outline;
  `python -m robo.maprun status` prints it), a name with *Save* and *Load* (the field offers the
  robot's saved maps, `MapStatus.saved_maps`), and *New map*. A button works only when it can, and its tooltip
  says why not: the robot online and its mapper heard from within 6 s; *Explore* needs control free (the explorer is
  an agent and never takes control from a holder, so this console must release first, and a latched stop must be
  cleared); *Stop* only while exploring; *New map* and *Load* not while exploring; *Save* and *Load* need a name. A
  command waits for the robot's answer (the refusal and its reason show beside the status). The ordinary Stop and
  Take control end a run with no help from the tab. A loaded map is one the robot goes on with unverified: it will not
  explore it until its place on it has been checked.
  **The explore director** (a row of the strip, [director.md](director.md)): a selector, *On-board* (the robot's own rule) or *External*
  (the explore director on the lab server, which the robot waits a bounded time for), goes out with *Explore*. While a run is active the
  selector shows the run's own director (from `MapStatus`, whoever started the run) and is disabled ("the run in progress uses the
  external director; this choice applies to the next Explore"); idle, it is the free choice for the next *Explore*, kept across runs. With External selected
  and a director heard, a text field with *Set goal*, *Add hint* and *Clear* sends the director what the run is for ("Find the
  bedroom"), a hint to it ("the hallway has different carpet"), or drops both, without writing anything to the robot; Enter sets the goal
  when the director holds none, else adds a hint. Under the row: the goal in force and where it comes from, the hints, and the
  director's last choice with its reason (from `MapStatus`). A console goal wins over the director's goal file until *Clear*; a new map
  keeps the goal and drops the hints. The same without a window: `maprun goal "..."`, `hint "..."`, `clear-goal`, `status`, `explore --goal "..."`.
  **A question to the director** (the row under it, [director.md](director.md#questions)): a selector of the pictures (*all*: the
  robot's cameras, the lab cameras and the map; or one of *robot camera*, *lab cameras*, *map*, *keyframes*), a text field and *Ask*
  (or Enter) ask the director's local model about what they show now ("is the door ahead open?"). It works whenever a director is
  heard, whichever director the run uses. Under it, newest first, at most 8: this console's questions still waiting, and every answer
  heard for the robot (this console's, another's, `maprun ask`'s, the asker named when it is not this console): the words, the model
  and how long it took, the pictures by time, the robot's measured values beside it, and the line that an answer is a model's opinion
  from pictures, not a measurement. No reply within 45 s is listed as an answer that says so. The same without a window: `maprun ask "..."`.
  **Off limits** (side panel): *Mark* turns a drag on the map into a rectangle the robot keeps out of (grown out to
  whole cells; a right click drops a drag; a click selects as before), *Undo* sends the list as it was before this
  console's last change, *Clear* sends none (Undo brings them back). The tab sends the whole list each time
  (`MAP_COMMAND_SET_OFF_LIMITS`) and draws what the robot says it holds (`MapStatus.off_limits`, hatched), a list
  sent and not yet answered dashed in its place; a refusal says why under the buttons. The cells are also the map's
  `off_limits` layer, a layer box like the others.
  **Join maps** (side panel, rover-bot#164): pick map *A* and map *B* from the robot's saved maps and, if wanted, the joined map's name
  (empty: `join-<A>-<B>`, shown greyed in the field). *Preview* sends the join as a dry run (`MAP_COMMAND_JOIN_MAPS`, `dry_run`) and
  turns the picture into the preview: A's grid in grey in its own frame and B's in orange, moved into A's frame by the verdict's
  transform, A's origin a cross, B's origin a ring with a tick along its +x (dashed: where the joined graph's solve put it). A line at the
  top says "computing" while the robot works (`MapStatus.join.running`; seconds, up to a minute on the rover's Pi), then the verdict, the
  matches used and left out and whether the home marker was used, or REFUSED with the robot's words; the panel lists the whole report.
  The grids are asked for by name (a `MapRequest.saved_map` query, [interfaces.md](interfaces.md) section 9); a mapper too old to send
  them gets the verdict and words saying why there is no picture. While the preview is open a drag pans, the wheel zooms, nothing
  is picked or marked, and the live view's zoom, Follow and fit are left alone; *Close preview* brings the live map back as it was
(Follow switched meanwhile is taken up then). A grid that does not come is fetched again up to 4 times, counting only fetches begun. *Join* saves the joined map (A and B stay), *Join and load* also goes
  on with it (the mapper restarts, and the preview closes). All three are off, saying why, while a run or another join is on, with
  fewer than two saved maps, for A = B, and (Join) for a name that is taken.
  **Continue A from here** (the button under Join): the map the robot is on is saved, joined to the saved map A, and the mapper goes on with
  the joined map from where the robot stands (`MAP_COMMAND_JOIN_AND_CONTINUE`, [interfaces.md](interfaces.md)); B's box is not used. The name
  field names the joined map; the map the robot is on is saved under the name it has, else its id. The panel then says where the robot is in
  the joined map, and "continuing" or "not continued". It is off, saying why, as Join is (one saved map is enough), for an A that is the map
  the robot is on, and while the pose is unknown, LOST or not verified. A placement by hand goes along only when the open preview is of A and
  the map the robot is on, under Join's rule: checked first. The tooltip says what will be saved under which name.
  **Placing B by hand** (in the open preview, for maps the matches alone cannot place; `robo/console/join_place.py` has the geometry): with
  *Place B* on, a drag on B (inside its thin outline) moves it, Shift+drag anywhere turns it about the small ring, which is the middle of where
  the two maps overlap, or of the view when that is off the screen; a drag beside B pans and the wheel zooms as before, a right click drops the
  drag. Alt+arrows move B by 2 cm the way the arrow points on the screen, Alt+Shift+left and right turn it by 0.5 degrees (Option on the Mac; the
  bare arrows drive the robot). B starts where the robot's last answer puts it; with no answer its middle starts on A's, not turned. The panel shows
  the placement as numbers (B's origin in A's frame and B's turn) and whether it was checked. Nothing is sent while B moves. *Check* sends a dry
  run with the placement (`MapCommand.has_align`, `align_*`); *Join* and *Join and load* send the same numbers, and are off until a check of
  exactly that placement says the maps would join. Then B is drawn where the robot puts it, and where you put it is dashed; otherwise B stays where
  you put it, and the robot's answer, if it has one, is dashed. The words under the headline say what the answer means: it agrees; the placement
  decided (look at the walls); it is contradicted; it was not judged; or an older mapper ignored it, and then Join is off until *No placement*.
  *Robot's answer* takes the dashed pose as the placement (to be checked like any other); *No placement* drops it and brings back the robot's own
  verdict, and Join then sends none. A placement is of one pair of maps: another A or B, a new *Preview* and *Close preview* drop it. While B is being
  placed Ctrl+Z does not undo an object edit. Without a window: `maprun join --align`.
  **The same without a window:** `make map-run CMD="explore --wait --time-limit 300" HOST=rover.local` (or
  `python -m robo.maprun --connect rover.local explore --wait`) sends the same `MapCommand`s through the same
  `MapControl` (`robo/maprun.py`; `CMD` is `explore [--box X0 Y0 X1 Y1] [--time-limit S] [--speed MPS] [--director onboard|external] [--wait]`
  (`--director external` asks for the explore director, [director.md](director.md); `status` and the followed lines then say who chose last and why),
  `stop`, `new-map`, `save NAME`, `load NAME`, `join A B [--name N] [--dry-run | --load] [--align X Y DEG]` (two saved maps into a new one on the
  robot, or with `--dry-run` only the verdict: B's transform into A's frame and the matches; `--align` says about where B lies in A, for maps the
  matches alone cannot place, and the verdict says whether it decided and how far B ended from it; rover-bot#164), `off-limits [X0 Y0 X1 Y1 ...]` (the whole list; none clears it),
  `goal "TEXT"`, `hint "TEXT"`, `clear-goal` (to the explore director; each waits for the director's state to say it holds the
  instruction, exit 3 when no director is heard) or `status`, which also says the director's goal and hints when one is heard;
  `explore --goal "TEXT"` sends the goal first, uses the external director and does not start if none takes the goal;
  `ask "TEXT" [--view rover|lab|map|keyframes|all] [--keyframes N]` asks the director's local model about what the robot and the lab
  cameras see and prints the answer in words, the pictures by time and the robot's measured values beside it, exit 3 when no director
  answers, 1 when it could not, [director.md](director.md#questions)). With `--wait` it follows `MapStatus` and prints one line for each
  change (state and activity, the pose, the path so far, the stations, how the run ended, a refusal's words) until
  the run ends. Exit status: 0 for a run that finished, was stopped or reached a limit it was given; 1 for any other
  end (blocked, pose lost, a person took over); 2 when the robot refused; 3 when the mapper is not heard from or goes
  silent for 6 s (a Stop is sent anyway); 4 when it was interrupted and the robot did not confirm the stop; 130 and
  143 when Ctrl-C or SIGTERM stopped it and the robot confirmed. An interrupt sends Stop first and waits (up to 30 s)
  for the robot to say the run is over, so the tool never leaves the rover exploring. It ends by itself; it needs no
  `timeout` round it. A run driven this way is the run the Map tab starts: the robot's own service records it.
- **Map.** Shown, after Current state, once the robot publishes a pose or a map (docs/interfaces.md §9; no robot
  is named in it): the occupancy grid drawn from the tiles as they arrive (pan by dragging, zoom with the wheel,
  *Follow robot*, *Fit map*), the robot with its heading, its position uncertainty (2 sigma, from the covariance) and
  the range sensor's cone at the head's pan (from the State and the description's geometry; drawn only while the
  sensor gives real echoes: the firmware's 999 is no echo, and a robot without a sensor draws no cone and no legend
  row for one), the **path driven** (the blue track: the pose messages, decimated to a point every 5 cm or 5 degrees,
  a stretch each, so a jump of the pose, a home fix, a loaded map or a new map id breaks the line instead of drawing the jump;
  a stretch driven by hand, when `MapStatus.end_text` says "mapping (driven by hand)", is dashed and paler) with the
  stations as numbered dots on it (redrawn when a correction moves them, the places recognised again dashed; nothing is
  drawn straight from station to station: stations exist only where the rover stopped to sweep, so that line cut corners and,
  after a stretch driven by hand, crossed walls). **A console that opens mid-run** has no pose history of its own, so
  it asks the robot for its **`MapTrail`** (`map/trail`, [interfaces.md](interfaces.md) §9: the rover's own thinned path, 2048
  points at most, pushed when it changed at most every 10 s and answered on a query like the tiles): `MapModel.apply_trail` draws
  it in place of what the console drew itself up to the trail's last point, keeps the poses heard after that and goes on from its
  end; a segment start (a home fix, a loaded map, the oldest point) breaks the line, and a stretch driven by hand keeps its dashed
  pale style. The console asks once it knows the map and holds no trail, every 10 s up to 6 times (a robot without a trail
  publishes none and is not asked for ever); the map archive keeps the newest trail in each snapshot's meta (`trail`). The labelled objects (a click
  shows label, confidence and the keyframes it was seen in; the mouse over one shows its picture beside it: the
  newest keyframe it was seen in that frames its whole box, else the newest that shows its centre, cropped to the
  box and outlined, its place in the picture found by projecting the box through the keyframe's `CameraModel` (a
  pinhole, `mapmodel.project`); the JPEG at `image_url` is fetched off the GUI thread and kept,
  `robo/console/keyframe_images.py`), and switchable layers: surface gain, obstacles found
  by getting stuck, how often a cell was seen, cells marked off limits, and two overlays with a box each in the same group
  (on by default, remembered in the robot's settings): **Frontiers** and **Home** (below). The pose's state and flags (`STUCK`, `SLIP`, `VISION_LOST`, `LOST`)
  are in the header. The lab cameras' pose of the robot (`LabPose`; in simulation the twin's true pose) is listed
  in the side panel; the lab frame and the map frame are not related on the bus, so *Draw on the map* takes the
  two poses as the same place now and draws it with that offset. A tile is used when its revision is not older
  than the one that last wrote it, so tiles in any order give the same map; a gap in the revisions asks the robot for
  the whole map. The grid is cached as one image of a pixel a cell and only changed tiles are painted again
  (`robo/console/mapmodel.py` holds the state without Qt; `tabs/map.py` paints).
  **Frontiers layer** (robo-control#124). The numbers in the director's reasons ("Frontier #30 is untried ...") are the
  mapper's frontier ids; the layer draws the frontiers of the newest `ExploreCandidates` (`map/candidates`; the director's
  `ExploreChoice` and the status say which was taken) at their places, each a diamond with its number, in the map's
  orientation and clear of the object names, the legend, the compass and the robot. A ring of the frontier's length (`size_m`)
  is drawn round it when large enough: the message has the middle and the length only, so no direction is invented
  (two fields for one would be the proposal). Looks: **filled** = untried and reachable; **hollow with a dot** = tried;
  **red outline** = a leg at it stopped short; **dotted grey** = no way found; **white ring and a dashed line from the robot** = taken
  for this leg; **amber dashed ring** = the robot's own pick, when the director took another; **faint, smaller** = offered
  at an earlier decision and not now (kept by number for the run: "#30" mentioned five decisions ago can still be found;
  at most 80, the longest unseen dropped first). A new run (ids restart: a lower decision id, the run's clock running
  back, or the status turning to EXPLORING again), a new map or a status of another map clears them all; when the run ends
  everything stays but is drawn half as strong and the line goes. Hover a marker for its numbers (way length, unseen floor,
  tries, stops, edge, where) and, for the one taken, who took it and the director's reason; a click puts the same in the side
  panel. `python -m robo.maprun status --frontiers` prints the list as text (waits up to `--frontiers-wait` s for the next
  decision: offers are not kept on the bus). The mapper offers them in every run with an external director; in an on-board
  run only once the rover's mapper publishes them for information (`ExploreCandidates.for_information`, `wait_s` 0, rover-bot
  `feat/148-candidates-info`): until then the layer's tooltip says so and the layer is empty.
  ![Frontiers over the fake room, 1220x760](img/frontiers-1220x760.png)
  A recorded real session (the rover's run of 2026-12-10, 1220x760):
  ![Frontiers over a recorded real run](img/frontiers-recorded-1220x760.png)
  A console that joined mid-run (the fake mapper, `make console-shots-late`): the home marker, and the path driven before it
  existed, from the mapper's `MapTrail`:
  ![A console that joined mid-run: home marker and the path so far](img/map-late-home-trail-1220x760.png)
  **Home layer.** The home marker, the 30 cm tape triangle (outline, its centre at the map's origin, its point toward +x), drawn
  in true size (never under a few pixels) and orientation under the view's rotation, named "home", in the legend. Only
  for a map whose mapper says its origin is the home marker: `MapStatus.home_map` (additive, field 31, with `home_fixes`,
  `home_fix_age_s`, `home_fix_shift_m` for the tooltip: when the last home fix was applied and how far it moved the pose).
  Nothing is assumed: a mapper that does not publish `home_map` shows no marker, and the box's tooltip says why (the rover's
  mapper keeps the fact in the map's manifest line `home 1` and in `run.txt`; rover-bot#163 publishes it). During a Go home
  run the **staging spot** the run drives to first is drawn as a ring with a cross, named "stage", with a dashed line to the
  marker (`MapStatus.home_stage_x_m`, `home_stage_y_m`, `home_stage_valid`, fields 35 to 37, set while `home_phase` is approach or
  search); its tooltip gives its distance from the marker and the phase.
  **The robot's viewpoint.** *Camera*
  in the View panel puts one of the robot's cameras (the mast first) over a corner of the map, with its frame age, so
  the map and the camera are seen at once. It is on by default for a robot that announces a camera; once the operator
  has toggled it, the choice saved in the robot's settings (`map_camera_inset`) wins. The inset shows the frames the
  Current state tab's view of that camera already reads (no second connection to the camera), keeps the mouse (a drag
  on it never pans the map), and **never moves by itself**: it sits top right until the operator moves it (#169). Drag
  it (a press that moves a few pixels) and on release it snaps to the nearest of four corners, each clear of the compass,
  the scale bar and the legend (top right, top left, bottom left, bottom right). Right-click it for the menu: a size
  (small, medium, large: 0.6, 1.0 and 1.4 times the usual share of the picture) and a corner. Corner and size are saved
  with the choice in `map_camera_inset` (`corner`, `size`), per robot, and come back at the next start; a new window
  size keeps the corner and re-sizes. While the robot's marker is under it the inset is translucent (35 % opaque) and
  opaque again once the marker is 12 pixels outside it; it does not move. *Field of view* draws what the
  camera sees as a wedge from the lens (`mast_x_m` ahead of the robot's origin) along the heading plus the head's pan
  (from the State), out to *the range the camera certifies floor* (1.0 m; the box beside the checkbox; saved as
  `map_view_wedge`), through the same orientation as everything else. Its width is the camera's horizontal field of
  view: from the newest `Keyframe`'s `CameraModel` (2 atan(width / 2 fx), the mapper's own calibration), else the
  description's `mast_fov_deg`, else 54 degrees, which is this rover's 648 x 486 px camera at f = 632 px (2 atan(324 /
  632) = 54.3 degrees, from the rover-bot calibration); the legend names the angle and the reach. It is what the map
  can learn from at the moment, and it takes the sonar cone's place now that the rover has no range sensor that
  hears. **Objects choice** (Layers, `established` / `all` / `none`, remembered as `map_objects`). By default an object
  gets a marker and a name only when it is established, which is the labeller's word (`slam.established`, the rule and the
  numbers behind it in [labeller.md](labeller.md#merging)); the others are small faint dots, which can be hovered, clicked,
  selected and edited like any other, and have a name under the mouse, when selected, or once the view is zoomed in to 200
  pixels a metre. `all` gives every object a marker, and a name where there is room; `none` hides objects. The count line
  says "129 shown of 175 objects, the rest faint" (an object under the mouse or selected is always drawn in full). Names are written without the confidence (it is in the tooltip), never over one another, and few when
  zoomed out (3 + scale / 10, at most 30), established objects first, then chosen by sightings (keyframes), then footprint size, then confidence; more appear as
  the view zooms in. A footprint is drawn as a thin unfilled box only when it is not square: the labeller gives most
  objects a square footprint of a guessed size, and those get a round marker instead. Grouping identical labels is
  left to the labeller. ![the archived 175-object map: established objects in full, the rest faint dots](img/objects-recorded-1220x760.png)
  <a id="editing-the-objects"></a>**Editing the objects** (robo-control#99, [labeller.md](labeller.md#operator-edits-combine-separate-undo)).
  *Select:* a click selects one object, Ctrl+click (⌘ on macOS) adds it to the selection or takes it out, Shift+drag draws
  a rubber band that selects the objects inside (with Ctrl: adds them; a plain drag still pans). Selected objects are
  ringed in blue and the status line counts them ("3 selected"). *Act:* right-click on a selection (a right click on an
  object outside it selects that object alone) offers **Combine N objects** (two or more), **Separate...** (one object) and
  **Undo last edit**; the **Edit** menu has the same three and Ctrl+Z is the undo of the newest edit in force. Separate opens
  a dialog with the object's keyframe crops as thumbnails (from the rover, else the keyframe mirror, fetched off the GUI
  thread); the operator ticks the pictures that show another thing (not none, not all), and a picture that cannot be had
  leaves its keyframe id, station and bearing in words. Every action is an `ObjectEdit` on the bus and the result is
  what the labeller publishes next: the console changes nothing itself. While an edit waits for its ack the three
  actions are off and the status line says so ("combine sent, waiting for the labeller"); a refusal shows the ack's
  detail ("combine refused: ..."); BUSY is sent once more; no answer in 12 s gives it up ("no answer from the labeller").
  *The list:* the **Edits of the objects** panel above *Selected* shows the labeller's `ObjectEditLog` in order (time,
  who, what), an undone edit struck through, and **Undo** on each edit in force. The splits the labeller made by itself are in
  the same list ("labeller: automatic split into #17, #52 (both in keyframe 41)"), each with its own **Undo**, which makes the
  parts one object until that undo is itself undone or the operator separates them; *Undo last edit* (Ctrl+Z) takes back operators' edits only, such an undo included. An object an operator made or changed
  has a small blue diamond and says so in its details and in the hover (`operator_edited`, `merged_from`). The status
  line also says "labelling: N waiting, M named" while the labeller has keyframes to name
  (`MapObjects.keyframes_waiting` / `keyframes_named`; hidden when both are 0). Tests:
  `tests/test_console_object_edits.py` (the fake labeller on the tab's signals and on a bus, and the real `Labeller` with a stored
  history); pictures `build/console-shots/object-edits-selection-menu.png`, `object-edits-list.png`.
  **The frame behind a station or a label.** A click on a labelled object or on a station selects it and
  opens the keyframe picture it came from in the side panel (the JPEG at `image_url`, fetched like the hover
  picture, off the GUI thread, kept in the same cache), with the object's box outlined where it projects into that
  picture, a caption (`2/3  kf 17`) and *Prev* / *Next* to step through the other keyframes of it (an object's, newest
  first, those that show it before those that do not; a station's pictures). When the rover is off or the picture is
  missing the panel says why in words ("the rover did not answer, it may be off", "HTTP 404") and the object's text
  stays. **Pictures while the rover is off.** The rover is on only during floor sessions, but the map, its objects and
  labels outlive it, so the pictures must too: the lab server's keyframe mirror ([lab-server.md](lab-server.md#keyframe-mirror))
  keeps a copy of every keyframe picture and the console asks it when the rover does not give one. The console asks the
  rover's `image_url` first; if that fails (no answer, or an HTTP error) it asks
  `<mirror>/keyframes/<robot>/<map_id>/<keyframe_id>.jpg`, the robot being this window's, the map and the keyframe
  those of the `Keyframe` message. A rover that did not answer is remembered as off for a minute and its pictures
  are asked of the mirror at once, so a dead rover costs one 3 s timeout a minute, not one a picture. A picture from
  the mirror says *from the lab server's copy* under it (the hover's second line, the side panel's note); when neither
  has it the note says both: "the rover is off and the lab server has no copy of keyframe 12 of map
  map-20261210-001119". The mirror's address is `http://mira:7453` unless `$ROBO_KEYFRAME_MIRROR` (which wins; empty
  turns the fallback off) or the `keyframe_mirror` key of this machine's `~/.config/robo-control/console.json` says
  otherwise (empty: off). Tests: `tests/test_console_keyframe_mirror.py`. The side panel scrolls when the window is too short for all of it. **Orientation.** The map is drawn with its +x axis pointing down the screen and +y to the right
  (*Map +x points* in the View panel: down, right, up or left, a quarter turn and never a mirror). A map begun at the
  lab's home triangle with the rover facing south has +x south and +y east, so the default puts north up and east right;
  the compass mark in the top-left corner points to north on that assumption (and says so in its tooltip). One pair of
  functions, `MapCanvas.to_screen` and `to_map`, carries every drawing and pick; the choice is kept per robot in the
  settings (`map_orientation`).
- **The rover's view** (docs/interfaces.md §14, robo-control#125). Over the robot's video, wherever it is shown (the Current
  state tab's large and inset views, the mirrored view, the Map tab's camera inset), the console draws what the robot believes it
  sees, from its `CameraView` messages and nothing else (no camera model in the console; `robo/console/camera_overlay.py`):
  the **floor-end line** across the column bands (green where the floor was followed to the reach, red at a foot, grey bars where
  the band is unknown) with light shading of the floor it certifies; the **body's corridor** as two amber lines converging up
  the picture; the **stop line** across it at the stop distance (`stop 0.72 m`, or the rest gap of the near rule; none when the
  stop is inside the blind strip); the **blind strip's** edge, labelled in the bottom-left corner; **range ticks** (0.6, 1.0, 1.5,
  2.0 m) along the corridor; the **nearest foot** in the corridor with its range ("0.56 m", a ring at its place);
  **remembered feet** of the near rule as dashed lines; and, while the rule is stopping the rover, the **verdict** as the robot's
  log has it in a red box under the camera's name. The floor model's line ("6 prototypes, exposure gain x1.00") and, when
  the frame was not followed, why, are at the bottom right. Everything scales with the widget.
  **Matching.** The video carries each frame's exposure time (`X-Timestamp-Ns`); a message is drawn over the frame whose exposure
  is within 70 ms of its `frame_ns`. While the head sweeps, a message is never drawn over a frame of another pan; with the head
  still, the newest message is drawn over later frames, labelled "N ms from this frame", fading after 0.15 s and gone after 0.5 s
  (stale means nothing is drawn). A frame with no exposure time gets nothing. **Toggle.** *Rover's view* (the check box beside
  the camera boxes on the Current state tab and the Map tab's View panel; one switch for all of them; on by default; there
  once a `CameraView` has been heard, so a robot with no mapper has no such box) is
  remembered in the console's settings (`camera_overlay`). Tests: `tests/test_camera_overlay.py` (geometry from the message,
  matching, offscreen paints at three sizes over a real frame of the lab floor).

  ![The overlay on the rover's video: the far rule stopping on a foot at 0.56 m](img/camera-view-overlay.png)
- **The range sensor's zones** (robo-control#190, `robo/console/tof.py`). A robot with a time-of-flight range sensor on its
  pan head (the rover's VL53L8CX, 8 x 8 zones beside the camera) is shown in four places, from the frames in its run's
  record (`rec/events`, records of kind 19: docs/interfaces.md §15) and nothing else.
  **Over the video** of the camera the sensor sits beside (the Current state tab's views and the Map tab's inset): every
  zone as a four-cornered cell where it falls in the picture, filled and outlined in its range's colour (red at 0.2 m,
  amber at 0.7 m, green at 1.5 m, blue from 3 m) and labelled with the range in metres (no labels in the small inset). A
  zone the sensor gives no vouched-for range for is a dotted grey outline, with a cross when the sensor did give a
  range it does not vouch for. A zone is placed by projecting the point at its range through a pinhole camera: the
  camera's model is the newest keyframe's (`CameraModel`), else the description's `mast_fov_deg`, else 54 degrees; the
  sensor's offset from the lens is the description's (§3 `tof_*`), so a near zone is drawn a little to the side of where a
  far one in the same direction is (20.8 mm to the left is 45 px at 0.3 m and 3 px at 4 m); a zone without a range is
  drawn where its direction falls at 4 m. The sensor and the camera turn together, so the pan does not enter. Lens
  distortion and any tilt between the two are not applied. The zones are the newest frame's, not matched to the
  picture's exposure: they are drawn while that frame is younger than 0.6 s here, and not at all after.
  **In the status line** under the Current state tab's tables, *TIME OF FLIGHT*: the frame's size, the rate the robot
  takes frames at (on its own clock, over 2 s), the nearest vouched-for range, how many zones have one, and how many
  have no target or a status the sensor does not vouch for ("8x8 · 15.0 Hz · nearest 0.42 m · 60 of 64 zones valid · 3
  no target, 1 not vouched for"); amber when no zone has a range; red "STALE: the last frame came 3.6 s ago" when the
  frames stop. Its tooltip says what the zones are placed with and what was assumed. There is no line until a frame
  has been heard: the description's `tof_*` keys say where the sensor would be, not that it is installed.
  **On the map**, a ray a column from the sensor (at the robot's pose, the pan, and the mount) to what that column sees:
  the nearest return above the floor ends the ray in a dot of its range's colour, a return from below the floor's level
  (a step down) in a magenta ring, and a column that sees only floor is a faint green line as far as the floor was seen;
  two dotted lines mark the field's edges, and the legend names the nearest thing standing. A return is above, at or
  below the floor by its height, from the sensor's height (the description's `tof_height_m`, else the keyframe camera's)
  with a tolerance of 3 cm or 6 % of its distance; with no height known only the level and rising zones are placed.
  This is the console's reading of one frame for a person to look at, not the mapper's classification, which is what the
  occupancy layer shows.
  **On the schematic** of the Current state tab (`robo/console/schematic/diff_drive.py`), the same fan in the robot's
  frame: the sensor is a small board at its place on the head (the description's `tof_x_m`, `tof_y_m`), turning with the
  pan and lit while its frames are fresh; from it, the field (faint, dotted edges) and a ray a column with the map's
  marks and colours, over range rings that span every angle the head can turn the sensor to. The rings zoom to the
  farthest ray (0.5, 1, 2 or 4 m); when a sonar's beam is drawn too, the fan reads on the sonar's rings. A legend row
  names the nearest thing standing ("range sensor, nearest 0.42 m"). The board is drawn once a frame has been heard,
  whatever the switch says; the fan and its legend row go with the switch and with a stale frame.
  **Toggle.** *Range zones* (beside *Rover's view* on the Current state tab and in the Map tab's
  View panel; one switch for the videos, the schematic's fan and the map; on by default; shown once a frame has been heard) is remembered in the
  console's settings (`tof_overlay`). Tests: `tests/test_tof.py` (the record's bytes,
  staleness and rate, the projection and the map's rays, offscreen paints of the three places with made-up frames;
  `ROBO_TOF_SHOTS=docs/img` rewrites the two pictures here) and `tests/test_schematic.py` (the schematic's fan: its
  place and turn, where a ray ends, the switch, a stale frame, the sonar's rings).

  ![The zones over a flat grey picture: a wall at 2.1 m, a box at 0.42 m, the floor below](img/tof-zones-over-video.png)

  ![The same frame on the map, the head panned 30 degrees left](img/tof-fan-on-map.png)
- **A sensor that is not there** (robo-control#203, `robo/console/seen.py`). The console shows nothing about a sensor
  that is not installed: no switch, no status line, no table row, no text over the video, no legend row, no drawing. A
  sensor in the robot's description is not proof that it is installed (the rover's lists a sonar it no longer carries),
  so a sensor is there only once this robot's own data says so, in this window:

  | what | is there once | until then, none of |
  |---|---|---|
  | a sensor of the description (`State.sensors`) | it has given a real reading: a valid one; for `range` a real echo (valid, above 0, below the firmware's 999 and within `range_max_cm`) | its row in the sensors table; for `range` also "RANGE ..." over the video and the schematic's beam, rings, slow zone and "range: no echo" |
  | the sonar on the map | a real echo came in the last 20 s | the cone, its legend row |
  | the time-of-flight sensor | a frame has been heard (`rec/events`, kind 19) | *Range zones* (both boxes), the *TIME OF FLIGHT* line, the zones, the schematic's board, fan and legend row, the map's rays and legend rows |
  | the rover's view | a `CameraView` has been heard | *Rover's view* (both boxes), the overlay |

  Once a sensor has been seen, its silence is something to show: the row reads "no reading", the video "RANGE  no
  echo", the time-of-flight line "STALE". What has been seen is kept for the window's life and forgotten when another
  robot answers under the same id (its `Info` names another `hostname`, or a simulator takes the real robot's place or
  the reverse): each sensor is then shown again by its own first data. A camera is there when `Info.cameras` announces
  it; one that is announced and sends no picture is a fault, and its view says why. Tests:
  `tests/test_console_absent_sensors.py`.
- **Command line.** Shown, before History, while the robot's Info offers a command line (`limits` `cli`, the
  biped's `bipedd`; docs/interfaces.md §12; never for the rover): the robot's own lines (`cli/out`) scroll in a
  monospace transcript of the newest 2000 lines, whoever holds control, with each relayed line as `> line`. A line
  typed below (Enter or *Send*; Up and Down recall the lines typed in this window) goes out as a `CliLine` only while
  this console holds control as a person, with no stop latched, and while the adapter has a way to the robot
  (`cli` not `none (...)`); otherwise the input is off and a line under it says why (nobody or someone else holds
  control, an agent holds it, a stop is latched, the adapter's own reason). A line the adapter refuses
  (`CLI_DENIED`) shows the refusal right under it; a line the robot could not take (too long, not printable ASCII)
  is not sent and says so the same way (`robo/console/tabs/cli.py`, the client is `robo.cli_relay.CliClient`).
- **History.** The robot's recorded sessions, this machine's and the lab server's (below), and the Rerun viewer
  (`robo/console/tabs/history.py`): per robot its plots, state and messages, and the lab frame from above when
  the lab tag service saw it ([recording.md](recording.md#opening-a-session)).
- **Events.** Robot Events, control changes, Stops and session Notes in source-time order, filterable by
  severity and text; a line to add a Note to the session.
- **Setup.** Bind a game controller, see its sticks and buttons live, change its mapping, deadzone and the
  max-speed scale; the keyboard map; the robot connection and this machine's lab server endpoint (below). A banner states that input is not sent to the robot
  while this tab is showing (see Driving). The game-controller box says *No game controller detected.* when
  nothing is attached, and shows an amber notice when a controller is attached that the console cannot
  read (see Game controller).

## Map tab audit

Every control and readout of the Map tab, what it does, and how it was checked (robo-control#124). *Test* is a test
in `tests/test_console_map*.py` or `tests/test_console_mapper*.py` (the Map tab against the fake mapper,
`robo/testing/slam_fake.py`, alone and in the window) or in the file the row names; *render* is the offscreen picture (`make console-shots`, and
the pulled maps under `~/rover-data/maps/` rendered through the tab); *real rover* is what only the rover can show.
None of it has been driven against the real rover: it was powered off for this audit.

| control or readout | what it does | checked by | result |
|---|---|---|---|
| Explore | sends `EXPLORE` with the three limit fields; works only when the mapper is heard, control is free and the limits are usable (the tooltip says why not) | `test_the_buttons_send_the_commands_with_the_fields_limits`, `test_explore_needs_free_control_and_a_robot_that_is_online`, `test_explore_from_the_window_and_the_consoles_stop_ends_it` | ok |
| Stop | sends `STOP_EXPLORING` (the orderly end; the red STOP is separate); only while exploring | `test_the_tabs_stop_ends_it_and_releases_control`, `test_taking_control_ends_it_and_a_console_that_holds_control_cannot_start` | ok |
| Go home | sends `GO_HOME` with the time and speed fields (the box is not used); needs a map, free control and no run on; the status line says "going home: ..." and how it parked | `test_go_home_button_is_beside_explore_and_is_not_the_servo_home`, `test_go_home_drives_in_phases_and_parks_with_what_it_saw`, `test_go_home_without_the_marker_says_so`, `test_go_home_with_no_known_way_ends_blocked`, `test_go_home_follows_the_explore_rules_and_stop_ends_it`, `test_go_home_availability_needs_a_map_and_no_run` | ok; from the tab on the real rover: not checked |
| Confirm position | shown only while the map's pose is unverified or LOST; sends `CONFIRM_POSE`: the robot is where the map says | `test_confirm_position_is_there_only_when_it_is_needed_and_its_tick_is_for_one_confirmation`, `test_the_status_says_unverified_and_the_confirm_button_follows_it`, `test_confirm_pose_lifts_the_unverified_refusal_and_not_during_a_run`, `test_confirm_pose_finds_a_lost_pose_again_and_at_home_says_so` | ok; from the tab on the real rover: not checked |
| on the home marker (beside Confirm position) | a tick for one confirmation: `at_home` in the command, the pose becomes the map's origin; shown with the button, cleared when sent | `test_confirm_position_is_there_only_when_it_is_needed_and_its_tick_is_for_one_confirmation`, `test_confirm_pose_finds_a_lost_pose_again_and_at_home_says_so` | ok; from the tab on the real rover: not checked |
| time box, speed box | `default` is 0 and the robot uses its own; a typed value goes in the command | `test_default_and_typed_limits_both_reach_the_robot_and_the_tab_says_what_is_in_force` (window, fake mapper), `test_idle_then_explore_drives_the_room_and_ends_done` (bus) | ok |
| limits in force (line under the strip while a run is on) | the limits the robot says it works to (`MapStatus.limits`: time, speed cap, box or its own area), not what the fields say | the test above; `test_the_status_line_says_state_activity_frontiers_and_time` | added: nothing showed the speed cap or the box in force |
| area box `x0 y0 x1 y1` | an optional box for the run in the map frame; empty (the start state, and never filled from an earlier run's status): no box is sent or drawn and the words say "no box (the whole map)" (`test_the_box_field_is_empty_and_optional_and_nothing_is_sent_or_drawn_for_it`, `test_a_box_from_an_earlier_run_is_not_filled_in_or_sent_again`, `test_a_status_without_a_box_says_no_box_and_one_with_a_box_says_it`, `test_explore_without_a_box_says_no_box_and_a_status_without_one_says_so`); the director's brief names a box only when the run has one (`test_the_brief_names_the_runs_box_only_when_there_is_one`); a refusal for the box is shown whole (`test_a_refusal_for_the_box_is_shown_whole_and_the_status_line_carries_it`); the *Explore box* layer tick hides both outlines (`test_the_explore_box_layer_box_is_on_by_default_and_hides_both_outlines`); `maprun status` prints it (`test_the_status_says_the_box_in_force`) | `test_a_malformed_box_is_refused_with_words_next_to_the_field` (9 kinds of bad input), `test_the_parser_gives_the_numbers_back_for_commas_and_spaces`, `test_the_typed_box_and_the_box_in_force_are_drawn_where_they_are` (4 orientations), render `mapper-exploring-*` | fixed: `nan`, `inf` and a box beyond 1000 m were accepted, the reason sat only in the Explore tooltip, and no box was drawn; now a message under the field and the field outlined, the typed box dashed on the map and the box in force solid |
| director selector | *On-board* or *External*: who chooses the next frontier of the next run (`ExploreLimits.director` in the Explore command); the row below works with *External* selected or while the run on has an external director | `test_the_selector_goes_out_in_the_explore_command`, `test_a_run_with_an_external_director_enables_the_row_whatever_the_selector_says` | new (#122): the Map tab had no selector, only `maprun --director` |
| instruction field | the text for the director; kept when the tab is switched and while the row is off; Enter sets the goal when the director holds none (from any source), else adds a hint; a text over 200 characters says what a hint and a goal will keep of it | `test_enter_sets_the_goal_when_there_is_none_else_adds_a_hint`, `test_a_long_text_is_sent_whole_and_the_note_says_what_the_director_will_use`, `test_the_text_survives_switching_tabs`, `test_the_long_text_and_the_long_state_do_not_widen_the_tab`, `test_a_disabled_row_sends_nothing_even_on_enter` | new (#122) |
| Set goal, Add hint, Clear | send `DirectorInstruction` GOAL, HINT, CLEAR (docs/interfaces.md §11); the first two need text; all three work only with the director external and a `DirectorState` heard in the last 15 s (the tooltip says which is missing); the field empties when its text was sent | `test_each_kind_is_sent_with_its_text_the_sender_and_a_rising_id`, `test_the_buttons_need_text_but_clear_does_not`, `test_the_row_is_off_with_on_board_selected_and_says_why`, `test_the_row_is_off_with_no_director_heard_and_the_line_is_greyed`, `test_the_window_sends_instructions_to_a_director_and_shows_what_it_holds` (a real director), render `director-instruction-*` | new (#122) |
| ask: pictures, question, Ask, the answers | sends a `DirectorQuestion` (a query on `map/ask`) with the text, the views chosen, the console's label and a rising id; works whenever a `DirectorState` was heard in the last 15 s, whatever the director selector says; lists this console's questions waiting and every `DirectorAnswer` heard (`map/answer`, and the reply), each once, newest first, at most 8, with its pictures by time, the measured values and what an answer is not; a box of 5 lines that scrolls and never widens the tab | `tests/test_console_questions.py` (the tab, and the window against a real director with a stand-in model and a simulated lab camera), render `director-question-*` | new (#173) |
| director lines (goal, hints, last choice, a note) | what the director holds, from `DirectorState`: the goal and its source (console with who, file, argument), what a Clear returns to, the hints newest last with who; greyed *no director heard* when none publishes; a line saying what was sent until the director says it holds it; the last choice and its reason from `MapStatus` (shown once, here, while the run's director is external or the robot fell back from one) | `test_the_goal_its_source_and_the_hints_are_shown`, `test_the_last_choice_and_its_reason_come_from_the_map_status_in_one_place`, `test_sent_says_so_until_the_director_says_it_holds_it` | new (#122) |
| status line | state, activity, frontiers left, time of limit; why a run ended; a refusal's reason | `test_the_status_line_says_state_activity_frontiers_and_time`, `test_a_refused_new_map_is_not_a_restart`, `test_the_buttons_send_the_commands_with_the_fields_limits` | ok |
| map name field | the name for Save and Load; offers `saved_maps` | `test_load_sends_the_name_and_the_field_offers_the_saved_maps` | ok |
| Save | `SAVE_MAP` under the name | `test_new_map_and_save`, `test_the_buttons_send_the_commands_with_the_fields_limits` | ok |
| Load | `LOAD_MAP` by name, not while exploring | `test_load_sends_the_name_and_the_field_offers_the_saved_maps`, `test_mark_and_load_commands_and_when_they_work`, `test_a_saved_map_can_be_loaded_by_name_with_its_off_limits`; twin and `roverslam`, from the tab: `test_a_rectangle_marked_in_the_map_tab_is_kept_out_of_and_kept_by_save_and_load` (`tests/test_sim_parity.py`: Save, New map, Load) | ok |
| at home (beside Load) | a tick for one load: `at_home` in the command, the robot stands on the home marker and the loaded map counts as verified; works when Load does, cleared when sent | `test_the_at_home_tick_goes_with_one_load`, `test_load_at_home_says_so_and_the_map_is_verified` | ok; from the tab on the real rover: not checked |
| New map | `NEW_MAP`; the rover then restarts its mapper for some seconds | `test_a_new_map_is_shown_as_a_restart_and_the_tab_recovers`, `test_a_load_back_on_the_same_map_id_is_also_recognised_by_the_silence`, `test_a_mapper_that_does_not_come_back_is_said_to_be_gone`, `test_the_window_rides_out_the_fake_mappers_restart`, render `mapper-restarting-1220x760` | fixed: the silence looked like a lost pose (STALE, "not heard from", every button off); now RESTARTING, with its reason, and back when the mapper speaks. How long the real restart takes: real rover |
| Follow robot, Fit map | centre on the robot; frame everything | `test_pan_zoom_and_follow`, `test_follow_centres_the_robot_and_fit_frames_the_map` (4 orientations) | ok |
| drag, wheel zoom | pan; zoom about the pointer | `test_pan_zoom_and_follow`, `test_dragging_moves_the_map_with_the_mouse`, `test_zoom_keeps_the_point_under_the_cursor` | ok |
| orientation selector, north mark | which way map +x points; the mark points north | `tests/test_console_map_orientation.py` (4 orientations) | ok |
| Camera box and selector | one of the robot's cameras in a corner (top right until moved), with frame age; drag it to another corner, right-click for size and corner, translucent while the robot is under it | `test_the_camera_inset_mirrors_a_camera_and_can_be_turned_off_and_on`, `test_the_inset_shows_a_live_stream_without_a_second_connection`, `test_a_drag_or_click_on_the_inset_leaves_the_map_alone`, `tests/test_console_map_viewpoint.py` (default, saved choice, never moves in 4 orientations with Follow on and off, drag snaps and survives resize, menu, saved place and size, translucency, mirror, new map, tab switch), render `map-camera-*` | on by default now (#125); the real stream: real rover |
| Rover's view | the overlay on the camera inset (where the robot thinks the floor ends, the line it stops at); one switch with the Current state tab's; there once the robot has said what it sees | `test_the_map_tabs_rovers_view_box_hides_the_overlay_on_the_inset_and_follows_the_shared_switch` (`tests/test_camera_overlay.py`), `test_the_rovers_view_switch_appears_with_the_first_camera_view` (`tests/test_console_absent_sensors.py`) | ok; over the real stream: not checked |
| Range zones | the time-of-flight sensor's rays on the map and its zones over the inset; one switch with the Current state tab's; there once a frame came | `tests/test_tof.py`: `test_the_map_draws_the_fan_from_the_pose_and_the_switch_hides_it` (the rays), `test_the_map_tabs_range_zones_box_hides_the_zones_on_the_inset`; `test_the_map_shows_nothing_of_either_range_sensor_until_each_gives_data` (`tests/test_console_absent_sensors.py`) | ok; real sensor frames: not checked |
| Field of view box and range | the camera's wedge from the lens, to the floor-certified reach | `tests/test_console_map_viewpoint.py` (geometry, 4 orientations from the pixels, pan, the setting), render `map-camera-*` | new (#125); the real camera's field of view against the real floor: real rover |
| click on a station or label | the keyframe picture it came from, the object's box, stepping | `test_a_clicked_label_opens_its_keyframe_with_the_objects_box`, `test_a_clicked_station_opens_its_keyframes`, `test_the_frame_fails_soft_when_the_rover_is_off`, render `map-object-frame-*` | new (#125); real keyframe JPEGs from the rover: real rover |
| layer boxes (5) | show and hide occupancy, surface gain, stuck here, seen how often, off limits | `test_layer_toggles_change_the_picture`; `test_layers_the_mapper_does_not_publish_are_greyed_with_a_reason`, `test_a_new_map_forgets_which_layers_were_described` | fixed: a layer the mapper never described was an enabled box that drew nothing; now greyed, with the reason beside the boxes and in the tooltip ("published, nothing in it yet" is said too) |
| Frontiers | shows and hides the places the mapper offered to look at next, with their numbers, the chosen one and its reason; remembered | `tests/test_console_frontiers.py`: `test_every_frontier_offered_is_drawn_at_its_place_with_its_number_and_the_legend_says_what_the_looks_mean`, `test_the_layer_box_hides_the_markers_and_is_remembered`, `test_hover_and_click_give_the_numbers_and_for_the_chosen_one_the_reason`, `test_the_markers_follow_the_views_orientation` (4 orientations), `test_a_recorded_real_session_replays_into_the_board_and_the_picture` (a recorded session of the real rover) | ok |
| Home | shows and hides the home marker, drawn only for a map whose mapper says its origin is the marker (the tooltip says why not); remembered | `tests/test_console_frontiers.py`: `test_the_home_marker_is_drawn_only_where_the_mapper_says_the_map_has_one`, `test_the_home_triangle_has_its_true_size_and_its_point_toward_plus_x_in_every_view` (4 orientations), `test_the_home_layer_box_hides_it_and_is_remembered_and_the_marker_names_itself` | ok; against the real marker: not checked |
| Objects choice | *established*: a marker and a name for the objects seen often enough, faint dots for the rest; *all*; *none*; remembered | `tests/test_console_objects.py`: `test_established_objects_get_names_and_the_rest_are_faint_dots`, `test_a_faint_object_is_a_small_dot_that_the_mouse_and_the_zoom_name`, `test_the_choice_is_remembered_and_applied_at_start` | ok |
| Mark | a drag on the map is a rectangle, grown to whole cells, through `to_map` | `test_a_dragged_rectangle_comes_back_drawn_where_it_was_dragged` (4 orientations, from the drag to the painted pixels); twin and `roverslam`: Explore keeps out of it, `test_a_rectangle_marked_in_the_map_tab_is_kept_out_of_and_kept_by_save_and_load` (`tests/test_sim_parity.py`) | ok; the real rover keeping out of one marked in the tab: not checked |
| Undo, Clear | send the list as it was / none | `test_a_drag_in_marking_mode_marks_a_rectangle_and_undo_takes_it_back` | ok |
| off-limits text and rectangles | what the robot holds (hatched), a list not yet answered (dashed) | `test_off_limits_the_robot_holds_are_drawn_at_their_map_place_in_every_orientation`, `test_a_console_that_starts_later_draws_the_rectangles_the_robot_holds_and_a_load_changes_them`, `test_a_rectangle_the_robot_could_not_take_is_not_sent` | ok; they survive a console restart and a Load because the list is the robot's, in every `MapStatus` |
| Join maps: A, B, name, Preview | asks the robot for a dry run of the join and draws B's grid over A's where the answer puts it, with the verdict or the refusal in words; off while a run is on | `tests/test_console_join.py`: `test_preview_sends_a_dry_run_asks_for_both_grids_and_draws_b_moved_by_the_verdict`, `test_a_refused_preview_says_the_robots_words`, `test_the_join_is_off_while_a_run_is_on`, `test_preview_from_the_window_against_the_fake_mapper` | ok; from the tab on the real rover: not checked |
| Join | saves the joined map under the name (a taken name is refused here); A and B stay | `test_join_and_join_and_load_send_the_name_and_a_taken_name_is_refused_here` (`tests/test_console_join.py`), `test_a_pair_the_matches_cannot_place_is_placed_checked_and_joined` (`tests/test_console_join_place.py`: the window, to the fake mapper's saved map) | ok; from the tab on the real rover: not checked |
| Join and load | as Join, then goes on with the joined map (`load_joined`); closes the preview | `test_join_and_join_and_load_send_the_name_and_a_taken_name_is_refused_here`, `test_join_and_load_from_the_window_brings_the_joined_map_up` (`tests/test_console_join.py`: the command, and the joined map coming up as the live one), `test_a_joined_map_not_continued_is_not_called_refused` (what is said when it is joined but not continued) | ok; from the tab on the real rover: not checked |
| Continue A from here | saves the map the robot is on, joins it to A and goes on with the joined map, the robot's place carried; closes the preview; off without a known, verified pose | `tests/test_console_join.py`: `test_continue_can_says_why_not`, `test_continue_a_from_here_sends_a_and_the_name_and_says_where_the_robot_is`, `test_continue_takes_a_placement_only_of_a_and_the_map_the_robot_is_on`, `test_continue_from_the_window_goes_on_with_the_joined_map` | ok on the fake mapper; on the real rover: not checked |
| Close preview | back to the live map with its zoom, centre and Follow as they were; there only while a preview is open | `tests/test_console_join.py`: `test_closing_the_preview_gives_the_live_view_back_as_it_was` (Follow on and off), `test_follow_switched_during_a_preview_is_taken_up_when_it_closes` | ok |
| Place B, Check, Robot's answer, No placement (open join preview) | move and turn map B by hand, ask the robot about it, take its answer, drop it; Join sends the checked numbers | `tests/test_console_join_place.py` (real mouse and key events, 4 orientations, to the `MapCommand` the fake mapper receives), render (`make console-shots-join`) | ok |
| lab pose, Draw on the map | lists the lab cameras' pose; relates the lab frame to the map once | `test_the_lab_pose_draws_once_related_to_the_map`, `test_the_lab_pose_without_and_with_cameras_and_across_a_new_map` | fixed: after a new map the alignment was gone but the note and the button text still said it was on |
| robot and heading | the pose, a heading arrow, red when LOST | `test_the_robot_is_drawn_where_the_pose_says`, orientation tests (heading) | ok |
| position ellipse | the covariance, 2 sigma | `test_the_robot_is_drawn_where_the_pose_says` (it sets a covariance), render | ok |
| path, stations, loop closures | the path driven (pose trail), stations as dots; stations redrawn when a correction moves them (the old line through the stations is gone: `tests/test_console_path.py`) | `test_a_correction_that_moves_the_stations_redraws_the_path`, render `map-recorded-*` | ok |
| labelled objects | boxes and names; a click selects, the mouse over one shows its picture | `test_a_click_on_an_object_shows_label_confidence_and_keyframe`, `test_the_mouse_over_an_object_shows_its_picture`, `test_an_object_without_a_picture_says_why` | ok |
| many objects | 100 and more stay readable | `test_a_long_run_of_labels_stays_readable`, `test_the_object_under_the_mouse_or_selected_is_always_named`, render with 120 synthesised objects on a pulled map (the pulled maps hold no objects: the labeller keeps them on the lab server) | fixed: every name was written, overlapping; now the most seen, the surest, the nearest, at most 30, none under the legend, compass or inset, the rest dots until zoomed or hovered |
| range cone | the range sensor's cone at the pan, its hit as an arc | `test_the_sonar_cone_follows_the_pan`, `test_a_range_sensor_without_an_echo_draws_no_cone_and_no_legend_row`, `test_the_echo_helper_reads_a_real_reading_only` | fixed: a sensor reporting 999 (no echo, or gone) still drew a cone; now drawn only while a real echo came in the last 20 s |
| legend | what the colours mean | `test_a_range_sensor_without_an_echo_draws_no_cone_and_no_legend_row`, render | fixed: always listed "sonar cone"; lists only what can be drawn, and the explore box when there is one |
| scale bar, grid, origin cross | scale in metres; grid at a round step | render only (every Map shot) | ok |
| state pill, flag pills | the pose's state (TRACKING, SLIPPING, STUCK, LOST), STALE after 2 s of nothing, RESTARTING, NO MAPPER | `test_the_header_shows_the_pose_state_and_its_flags`, `test_a_pose_that_stops_arriving_is_marked_stale`, the restart tests | ok |
| x, y, heading | the pose in the map frame | `test_the_header_shows_the_pose_state_and_its_flags` | ok |
| map id, revision, stations, objects | counts of what the tab holds | `test_the_fake_room_is_drawn_with_its_path_and_objects` | ok |
| "from ..." | the pose's `sources`, as the rover reports them | `test_the_sources_are_what_the_pose_says_never_a_constant`, `test_the_fake_rover_reports_no_sonar_either` | the tab was right (it joins `PoseEstimate.sources`); the fake rover said `sonar` and now says what the rover does (`wheels` only while driven, `camera`, `imu`); an empty list reads "nothing this frame" |
| "labels last updated N s ago" | the labeller (every 30 s) has been silent for 100 s | `test_a_silent_labeller_is_said_in_the_header` | added |
| a long run | hundreds of stations, 100+ objects | `test_a_busy_map_paints_quickly` (300 stations, 120 objects, a paint under 0.25 s), `test_only_a_changed_tile_is_painted_again_and_a_pose_paints_none` | ok; an hour on the real rover: real rover |
| the Mac sleeps, the labeller is down | the tab shows STALE / "not heard from" and goes on when messages come | `test_a_pose_that_stops_arriving_is_marked_stale`, `test_a_gap_asks_for_the_whole_map_once_in_a_while`, `test_a_silent_labeller_is_said_in_the_header` | ok as gaps in the messages; a real sleep and wake: real rover |
| checkboxes | the Follow, Camera and layer boxes | render | fixed: an unchecked box had no visible square in the dark theme; it has a border now and a filled blue square when checked |

**Needs the real rover (not claimed above):** the camera inset on the real MJPEG stream; how long the real
mapper's restart takes (the tab takes a status after more than 2.5 s of silence, or one on another map, as the
mapper being back, and gives up waiting after 60 s); `LOAD_MAP` of a real saved map from the tab; the speed cap
reaching the wheels; an hour of exploring; the Mac's sleep and wake; the real labeller's 30 s period.

**The map's resolution.** A tile cell is the rover's 5 cm cell (`cell_m`), one pixel of the cached grid image,
scaled to the screen without smoothing while a cell is at least a pixel (crisp squares). A 5 m room fitted to the
picture is about 4 pixels a cell. Looking at the pulled maps (`map-20261210-001119`, 7 tiles and 79 stations;
`map-20261209-204438`) at that zoom, and at 3 times it: what looks coarse is mostly the data, not the drawing. The
occupancy log-odds change from cell to cell along a wall, so a wall is a ragged band, and the tab blurs nothing.
The cheap improvement made here: an occupied cell beside a cell that is not occupied is drawn bright (an outline,
dimmer where the evidence is weak), so a wall reads as a line a cell thick at any zoom. What a real improvement
needs from the rover: a finer grid (the cell is the mapper's constant; 2.5 cm cells mean four times the cells for
the same floor, and only help if the camera's floor measurements are that precise) or a smoother occupancy (the
mapper averaging a cell's log-odds with its neighbours before it publishes a tile), or walls published as line
segments in a layer of their own so the console draws lines instead of cells. None of these is a console change.

## History

The History tab lists the robot's recorded sessions in one table, newest first: this machine's (the sessions
directory: `ROBO_SESSIONS_DIR`, else `~/robo-sessions`) and the lab server's, which its session service serves
([interfaces.md §8](interfaces.md#8-lab-sessions)). A session in both places is listed once, as this machine's.
The columns: start, duration, messages; **Where** (*this Mac*, *this machine* on other systems, or the lab
server's host name); **Size**, every file of the session, and **Video**, its video files (*—*: none), in MB and
GB; **Status**, *recording* while a logger writes the session, *cached* when a copy of a lab session is already
on this machine; the label.

The lab server's sessions are asked for on a worker thread at each refresh (every 5 s, and **Refresh**): on this
window's bus, or, with a lab server endpoint set (`ROBO_LAB_SERVER`, else the Setup tab's **Lab server**,
below), on a session of the tab's own that connects there, listening on nothing and publishing nothing, with
multicast scouting on unless `ROBO_DISCOVERY_SCOUTING=0`. A changed setting is used at the next refresh. The
line below the buttons says where it asked and what answered: *Lab server <host>: <n> sessions in <directory>
(…)*, or *No lab session service answers … : this machine's sessions only*, as for a window on a local
simulator (its bus is private) or in a namespace no session service serves (a worktree's console, a window on a
lab simulator).

**Open selected session in Rerun** (or a double-click) opens one of this machine's sessions at once. One of the
lab server's is first copied into the cache (`~/robo-sessions/lab/<namespace>/<session>`, or
`ROBO_LAB_SESSIONS_CACHE`): its manifest and `bus.mcap`, only what the cache lacks, so opening it again is quick
and a session still recording is brought up to date. The copy then opens the same way, without camera views
unless its video was copied before. **Open with video (<size>)**, shown when the selected lab session has video,
copies the video files too. Meanwhile a progress bar shows the bytes copied of those wanted and the file being
copied; **Cancel** stops the copy and keeps what it copied, and the next Open resumes it. One copy runs at a
time: the Open buttons are off until it ends. A copy that fails shows the service's or the client's words in red
under the buttons. Closing the window cancels a copy in flight.

## Robot connection

The Setup tab's **Robot connection** box shows what this window is attached to. Nothing in it changes the
connection: another robot or a simulator opens in a new window (**New Connection…**, below it). Its **Lab
server** field is the one setting in it, and it is for New Connection and History, not this window's
connection.

- **Attached to**: the robot's own `Info.hostname` and `Info.endpoints` (where its adapter listens), led by
  *SIMULATOR ·* when `Info.simulated`, and how this window reached it: *direct: tcp/<host>:<port>* or
  *found on the local network (multicast)*. With no `Info` or `State` from the robot for 3 s it reads
  *not attached — no data from <robot id>* (amber), and with a direct endpoint *no robot answered at
  <endpoint>*. A window on a simulator another window started reads so once that simulator stops.
- Namespace, robot id, controller id and label are listed below it.
- **Lab server**: where **New Connection** also looks for the lab server's simulator service and **History**
  for its session service, besides multicast and this window's bus: `tcp/host:port`, comma-separated, and
  for both services both ports, the simulator service's 7449 and the session service's 7450
  (`tcp/192.168.2.5:7449,tcp/192.168.2.5:7450`, or the lab server's Tailscale address; empty: none). An
  endpoint reaches the service listening there, and the other only while the two services are linked to each
  other (on the lab server both scout by multicast): Zenoh's gossip then gives the console the
  other's address. Zenoh peers do not relay, so with one port only, the other service is reached only through
  that gossip. The setting is this machine's, for every window and robot: `lab_server` in `console.json` of the
  settings directory (`~/.config/robo-control`, `ROBO_CONFIG_DIR`). Enter (or leaving the field) saves it; a
  value that is not `tcp/host:port` is not saved and the line below says why. With `ROBO_LAB_SERVER` in this
  window's environment, the line says that it wins over the saved value.

## New Connection

**New Connection…** (menu, ⌘N, or the Setup tab's button) opens one dialog per window listing everything this
machine could attach a console window to, refreshed while it is open:

| Group | Lists | Opens |
|---|---|---|
| Robots on the network | each robot whose `Info` a separate discovery session hears (name, id, kind, `Info.hostname` and address; *simulated* if `Info.simulated`); gone 6 s after its last `Info` | a console with multicast scouting on, in the robot's namespace |
| Running simulators | each simulated stack a launcher started on this machine and that still answers (robot, start time, whether a window is attached) | a console on that simulator's endpoint and namespace |
| New simulator | **+ New simulator: <Robot>** for each robot in `robots.json` whose repo is present and whose description has `launch.sim` | the launcher, `python -m robo.launch --robot <id> --sim`: it builds if stale, starts the stack and its own console window, and stops the stack when that window closes |
| Lab server (*host*) | the lab server's simulator service in this console's bus namespace ([interfaces.md §7](interfaces.md#7-lab-simulators)), heard on the discovery session (by multicast, and through the lab server's endpoint when one is set: below): one entry per simulator it runs, **<Robot> (simulated on <host>) — <id>**, with its state (*starting*, *running*, *stopping*) and who asked for it; then **+ New simulator on the lab server: <Robot>** for each robot it can start. The entries go with the service: none once it has not announced itself for 3 s | a running one: a console on its endpoints and namespace (its `bus_env()`); **+ New simulator…**: asks the service to start one, then opens a console on it |
| Other | the hosts opened by hand before, newest first, and **Other host…**: a hostname (`rover.local`), an IPv4 address or a bracketed IPv6 address, each optionally with `:port` (default 7447, the adapter's port), or a full endpoint `tcp/host:port`, plus the robot description to use | a console connected to that endpoint, multicast off |

An entry already open in a console window on this machine says *open in this window* or *open in another
window*; opening it gives a second, observing window (control hand-over follows the usual rules: a new window
never takes control by itself). An entry that cannot be opened stays listed, greyed, with the reason (a
robot or simulator in another bus namespace than this console's, a robot without a description here). A
hand-typed host that does not parse is refused with a message and **Open** stays off.

**Open** (the default button; Enter, or a double-click) starts the new window as a new process, detached from
this one, so closing this window does not close it; this window keeps its robot, its control and its
input. The dialog says *Opening…* (*Starting … building if needed, then the stack…* for a new simulator)
and closes once the new window is up; if the process exits first it shows why (the end of its output) and
stays open. Closed while a window is still opening, the progress and any failure move to a strip in this
window. A start that fails leaves nothing running.

**The lab server's simulators.** A lab simulator runs in a namespace of its own (`<ns>_labsim<k>`), so the
own-namespace rule above is the service's: the dialog lists only the service of its own namespace, and a
console from a development checkout lists none. Only a *running* simulator opens; a starting or stopping one
stays listed, greyed, with its state. **+ New simulator on the lab server** is off, with the reason in its
tooltip, while no service answers, while the service already runs its `max_running` (3 on the lab server), and for a robot without a
description on this machine. Opening it asks the service to start one (`requester` *<user>@<host> console*)
and says *Starting … on the lab server* meanwhile: the service builds the robot if needed, which takes up to
4 min; the dialog stays usable but opens nothing else until the answer, then opens a console on the new
simulator as on a running one. A refusal or failure shows in the service's own words (*the lab server already
runs 3 simulators (at most 3); stop one first*). **Stop simulator** (a button shown with a lab simulator
selected, also in its context menu) first asks: *Stop <id> on <host>?*, that a lab simulator is shared and
stopping it stops it for every console attached to it, on this machine and on any other, and how many console
windows on this machine are attached to it (the registry's count; the service does not say who is attached
from elsewhere, so the question says consoles on other machines may be). **Cancel** is the default button:
Enter answers Cancel whichever button has the focus, so only a click on **Stop simulator** stops it. Answered
Cancel, nothing is sent and the status says *Not stopped: <id> keeps running*. Confirmed, the dialog asks the
service to stop it; its entry goes with the next announcement. Closing a console on a lab simulator does not
stop it. The requests run off the GUI
thread; closing the dialog while a start is in flight stops waiting for it, not the start: the simulator comes
up on the lab server and is listed the next time. `ROBO_DISCOVERY=0` turns the lab group off with the rest of
discovery.

**Reaching the lab server without multicast.** Over a VPN such as Tailscale, or where multicast is dropped,
the dialog finds the service through the lab server's endpoints: `ROBO_LAB_SERVER=tcp/host:port[,tcp/host:port]`
(`tcp/<lab server>:7449,tcp/<lab server>:7450` serves History too) in the console's environment, else the **Lab
server** field of the Setup tab (above), saved for this machine.
The environment wins over the saved value, even when empty; empty means multicast only, the default. The
discovery session then also connects there (still listening on nothing, never publishing) and keeps scouting
unless `ROBO_DISCOVERY_SCOUTING=0`. Reached through it, the group's title says so: *LAB SERVER (<host>) ·
through tcp/192.168.2.5:7449 (ROBO_LAB_SERVER)* or *(saved setting)*. An endpoint that does not answer is
reported as that, *lab server tcp/… does not answer*, once the 4 s search is over; one that answers without a
simulator service in this console's namespace, as *no lab simulator service*. A value that is not
`tcp/host:port`, comma-separated, is not used: the group lists **Lab server setting not valid**, greyed, with
the reason, and looks by multicast only. A change of the saved value takes effect in an open dialog within a
second; its new session opens off the GUI thread.

The dialog is not modal: while it is open this window keeps sending its Intents at 20 Hz if it holds control,
and its STOP button and keys work. Opening it sends nothing to the robot; motion keys are released because
the window loses focus (a bound pad keeps driving, as whenever the window is not focused). In the dialog,
**Esc is STOP** for this window's robot, as everywhere in the console, and also closes the dialog; Space
outside the host field is STOP too. **Cancel** (or ⌘W) closes the dialog without stopping. While the *Stop
simulator* question is up, Esc is STOP for this window's robot and answers the question Cancel (the dialog
stays open), and Space is STOP and answers nothing. Opened at startup with no window (no robot chosen yet), Esc
cancels, and in the question answers Cancel.

## Driving

Only the window holding control sends `Intent`s, at 20 Hz from the GUI thread, so a frozen window sends
nothing and the firmware's timeout stops the robot. Motion is zero unless the operator is driving: a motion
key is held (only while the window is active and not while typing in a text field) or a pad stick is out of
its deadzone. The sticks drive directly; letting them go (inside the deadzone) zeroes motion on the next
tick. After taking control, after a stop, after HOME and after leaving Setup, motion stays zero until the
motion keys have been released and the sticks are back inside the deadzone once, so a stick still
deflected at that moment cannot make the robot lurch. The channels the keys and sticks drive come from
the description ([interfaces.md](interfaces.md) §3): forward `linear` or `vx`, turn `angular` or `wz`,
sideways `vy` where the robot has it, and the aim `pan`, else `crouch`; never `arm`. Pan (the biped's
crouch) is a setpoint and keeps its value between presses. It moves only while this console holds control, so taking
control never sends a pan angle built up beforehand. HOME (button, `H`, or the pad's Home button) sets
every position setpoint to its home value, so the Intents after it carry the home pan, and disarms motion
as a take or a stop does. HOME needs no other button held. The
Events tab shows the adapter's `HOME` and `HOMED` (or `HOME_DENIED`, `HOME_TIMEOUT`, which each adapter
sends after its own timeout: the rover 3 s, the biped 20 s). Closing the window,
or an internal error, sends Stop and then releases control.

**The biped.** Take control (it stays benched: a take never arms), press **ARM** in the safety bar and
wait for **ARMED** (the robot stands, mode `STAND`), then walk with the motion keys or sticks (`LIVE`).
Q / E (or d-pad up / down) lower and raise the stance (`crouch`, where its description gives it a range;
the deployed policy pins it at standing). **DISARM** benches it; **STOP** benches it hard (torque off) and
latches until control is taken again, after which it needs ARM again; HOME resets the servos (benched).
Releasing control leaves it armed and standing; the robot's own watchdog relaxes it after 5 s. A key asks
for the description's `key_scale` share of each channel (vx 60 %, vy 80 %, wz 50 % in the fixture)
times max speed; Shift for the whole share.

**While the Setup tab is showing, keyboard and pad input never reaches the robot.** The window sets an
input inhibit on its `Controller` (`set_input_inhibited`, from the tab-changed signal): the Intent stream
continues at 20 Hz if this window holds control, but every motion channel is zero and the pan setpoint
does not change, so entering Setup zeroes motion on the next tick. Pad buttons mapped to STOP, TAKE
CONTROL and Home, and the keys T / R / H, do nothing (the pad view still lights them). The STOP button,
Space and Esc, and the safety bar's TAKE CONTROL / RELEASE and HOME still work. Nothing re-arms while inhibited, so on leaving Setup
motion stays zero until the sticks are neutral and the motion keys released once. The
safety bar's game-controller cell reads *testing — not driving*.

The safety bar never draws one control over another. Its cells sit in a strip beside ARM, HOME and STOP:
in a narrow window descriptive text is shortened with an ellipsis (the whole of it in the tooltip) while
the pills that carry a state keep their width. Room to spare goes first to the Flags cell (until every
flag shows), then to the holder's name, then to the pad's name and the recording's. When it is short,
the Flags cell gives way first: it shows as many flags as fit, worst first, and a "+n" pill, in the
colour of the worst flag it stands for, for the rest (every flag is in the cell's tooltip and on the
Current state tab); the Gamepad caption becomes PAD only below that. The window cannot be made smaller
than its tabs need, nor than the bar's cells at their smallest beside its buttons (at least 1220 × 760 px;
a robot with ARM needs a little more width; the Setup tab asks for the most height), so no tab's controls
are squeezed over each other and no cell is cut off. In a short window the Setup tab's key table scrolls, and its ROBOT CONNECTION
box keeps the height its lines need.

### Keyboard

| Key | Action |
|---|---|
| W / ↑, S / ↓ | forward, back (while held) |
| A / ←, D / → | turn left, right (while held) |
| Z / C | sideways left, right (while held; only a robot with `vy`, the biped) |
| Shift (held) | full speed instead of the max-speed scale (the channel's `key_scale` share where the description gives one) |
| Q / E | pan left / right, 5° a press (1/36 of its range); the biped: crouch up / down, 1/36 of its range a press |
| — | no key arms or disarms: ARM / DISARM is the safety bar's button only (A is turn left here, and a bare letter is too easy to hit by mistake) |
| Space | STOP (not while typing in a text field) |
| Esc | STOP, always (in the New Connection dialog too, which it also closes) |
| ⌘N (Ctrl+N) | New Connection… |
| ⌘L (Ctrl+L) | Lab Cameras |
| T / R | take / release control |
| H | HOME (while holding control; not while typing in a text field) |

### Game controller (default mapping)

A pad is bound to one window explicitly in Setup, and the choice is saved per robot in
`~/.config/robo-control/<robot_id>.json`; a pad bound to another console cannot be bound. Buttons are
named by position (SDL GameController layout), so the same mapping works on Xbox, PlayStation and
Nintendo pads; the pad keeps working when the window is not focused.

| Control | Action |
|---|---|
| left stick Y (up) | forward |
| right stick X (left) | turn left |
| left stick X (left) | sideways left (only a robot with `vy`, in two-stick driving) |
| d-pad left / right | pan left / right |
| d-pad up / down | crouch up / down (the biped, whose aim is `crouch`, instead of left / right) |
| — | no button arms: ARM / DISARM is the safety bar's button only |
| east face button (B Xbox, A Nintendo, ○ PlayStation) | STOP |
| start / menu / + (`take`, shown as "take / release control") | on the press edge: take control while this window does not hold it, release it (motion zeroed, as R and the safety bar's RELEASE do) while it does; a held button does nothing more and a second press within 0.3 s is ignored. While a stop is latched the press takes again (clears the stop, as T does) instead of releasing. A stick out of its deadzone does not stop a release: no intent goes out once control is released, and a later take with the stick still out waits for neutral once. In Setup (pad input inhibited) it does nothing. The Gamepad cell's tooltip names the button (`tests/test_console_pad_toggle.py`) |
| north face button (Y Xbox, X Nintendo, △ PlayStation) | HOME |

The Setup tab draws the pad in one of two layouts, each with its own outline: Xbox-style, the default
(short grips that splay outwards; left stick and face buttons high, d-pad and right stick low), or
PlayStation / Switch Pro style (long, nearly parallel grips; d-pad and face buttons high, both sticks side
by side low). Bumpers sit on the top edge with the triggers behind them; pressed buttons light up, the
stick dots move and the triggers fill as the pad is used. Face-button letters come from one of three label
sets (Xbox, Nintendo, PlayStation). Layout and label set are saved
per robot (`pad_layout`, `pad_labels`) and the mapping dropdowns use the chosen label set. They change only
the drawing and the text: the mapping stays positional, so the east button is STOP whatever its cap says,
and a pad that enumerates as a Nintendo pad but is printed with Xbox letters works unchanged.

If no pad is readable but a USB game controller is attached, Setup shows a notice instead of an empty
list. On macOS the USB registry (`ioreg`, run off the GUI thread every few seconds while Setup is showing)
is searched for Xbox 360 (XInput) identities (vendor 0x045e, products 0x028e, 0x0719, 0x0291) and for
vendor-specific devices named controller / gamepad / Xbox; macOS has no driver for that protocol, so the
pad must be switched to a mode it can read. Other platforms, or a failing `ioreg`, show no notice. The pad
list is re-enumerated every 2 s as well as on hot-plug events, so a pad appears after a mode switch or
replug without restarting the console.

Single-stick driving puts forward and turn on the left stick, and has no sideways. Pan (crouch) is on the
two aim buttons in either layout, never on a stick; a held aim button moves it at half its range a second
(the rover's pan 90°/s). Stick values
pass a deadzone (default 0.12) and are scaled by max speed (default 60 %).

## The command tick's timing

The 20 Hz loop runs on a GUI timer, which an operating system may slow for a window it considers out of
use. The console measures the interval between its own ticks (`robo/console/tick_stats.py`): the State
tab shows the mean and the worst over the last 5 s, and with `ROBO_TICK_LOG=<file>` the console appends
one CSV line a second (window state, whether it holds control, whether a pad is bound, ticks, mean and
worst interval in ms).

`make tick-probe` runs the console against the fake rover, takes control, walks the window through
active, background (Finder in front), minimised and hidden, and prints the figures for each phase
(`ARGS="--phases active:20,minimised:240"` chooses them). It opens a real window and changes the front
application while it runs. A pad that is plugged in and remembered for the rover is bound as usual, and
the `pad` column records it. It also prints the longest gap between Intents as the fake rover received
them in each phase, which is what a robot's command timeout sees.

On macOS the window's minimise and restore animations run a nested run loop on the main thread in a mode
of AppKit's own (`dockmsg-mode`), in which Qt's timers do not fire. The console adds that mode to the
main run loop's common modes at start (`robo/console/macos.py`), so the tick keeps its period through
both animations.

## Without a robot

`make console-fake [DEMO=1]` opens the console against a fake rover (`robo/testing/fake_adapter.py`)
with generated camera streams; `DEMO=1` adds an agent that drives until you take control. From any window,
New Connection → **+ New simulator** starts the robot's simulated twin in a window of its own.
With `ARGS=--slam` (or `--mapper`, then Explore) it drives the fake room (`robo/testing/slam_fake.py`), whose objects include one that
is not established (the table leg, a faint dot) and two bins a fake labeller has split by itself, with the undo in the edits list.
`make console-shots` writes screenshots of the tabs to `build/console-shots/`, the Map tab (a fake pose and map
from `robo/testing/slam_fake.py`, `fake_session --slam`) at the window's smallest and largest size, its surface-gain
layer alone (`--tick map_tab.layer_boxes.surface_gain:3`: the screenshot options `--press`, `--fill` and `--tick` reach a
widget through a dict by its key), two off-limits rectangles marked while the fake mapper explores (`--mark`), the
join preview of two saved maps with map B placed by hand (`--place-b 'RIGHT DOWN DEG:S'`, `make console-shots-join` alone), the
camera inset and the field-of-view wedge over the map on a range sensor that hears no echo (`--no-sonar`), the click
on the crate showing the frame it was seen in (`--click 'X Y:S'`), the mouse over the crate showing its keyframe picture (`--hover 'X Y:S'`; with `--slam` or
`--mapper` the fake session serves the fake room's keyframe pictures, `robo/testing/keyframe_server.py`), and the
biped against its fake adapter (`robo/testing/fake_biped.py`, `fake_session --description
robo/testing/fake_biped.json`): armed at two sizes, its Setup tab, its Command line tab at two sizes (`tether` and
`stat` answered, `run` refused under its line) and after a STOP (the input off, saying why), and fallen
(`--biped-fall 5`: tipped over, a servo fault, a battery warning, benched by itself).

Crash records go to `crashes/` in the checkout (`robo/crash.py`). A new fingerprint is filed as a GitHub
issue with `gh`, but only for a crash in published code: a clean checkout of a commit that is on the
remote's default branch. A crash in a development worktree, with uncommitted changes, or in a copy of
the code stays a local record.

## External cameras

`make cameras`, or **File › Lab Cameras** (⌘L) in a console, opens a window showing cameras that belong to
the lab, not to one robot: one
tile per camera, with its name and the age of its newest frame. A camera is an MJPEG-over-HTTP stream.
The list is `cameras.json` in the settings directory:

```json
{"cameras": {"bench": "http://HOST:PORT/NAME"}}
```

`make cameras ARGS="--camera bench=http://HOST:PORT/NAME --save"` adds one and saves it. The window
only views; it does not record and sends nothing to a robot. On the lab server the same list says which
cameras are recorded into every session ([recording.md](recording.md#bench-cameras-lab-server)).
