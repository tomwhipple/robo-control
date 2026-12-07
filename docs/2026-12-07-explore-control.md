# 2026-12-07: starting and stopping exploring from the console (part of #98; rover-bot#46)

The Map tab gained a Mapper strip, and the bus gained two messages for it. The contract is
[interfaces.md §10](interfaces.md#10-driving-a-robots-mapper-explore-new-map-save); this records what was built and what
was proved.

## Built

- `MapCommand` (`robot/<id>/map/command`) and `MapStatus` (`robot/<id>/map/status`), with `ExploreLimits` and the
  enums `MapCommandKind`, `ExploreState`, `ExploreActivity`, `ExploreEnd`, `MapRefusal`. Additive.
  A command is a publication; its answer is in the next status (`reply_to`).
- Keys and delivery in `robo/bus` and `core/include/robo/bus_env.hpp` (status dropped on congestion, command never).
- `robo/mapcontrol.py`: the console's model without Qt (`MapControl`), the rules for limits and names, the words.
- The Map tab: Explore, Stop, status line, limits, name with Save, New map; `MapTab.command_requested` is wired to
  `BusBridge.send_map_command`, `BusBridge.map_status` to `MapTab.show_status`, and the window tells the tab each 100 ms
  whether the robot is online and who holds control.
- `FakeMapper` (`robo/testing/slam_fake.py`): the fake robot's mapper, idle until asked, exploring as an agent through
  the fake adapter's control lease; `fake_session --mapper`. The console takes `--press` and `--fill` for
  screenshots and demos.

## Proved here (tests/test_console_mapper.py, tests/test_console_mapper_ui.py)

Message round trips and keys; the buttons' rules; against `FakeMapper` on a real bus: explore ends done with the map
growing and the pose moving; stop ends it and releases control; a start while a person holds control is refused with
the reason and the person is undisturbed; pose lost, unverified map, bad limits and a latched Stop are refused; a
person's Take ends it at once and it does not resume; the console's ordinary Stop ends it; the time limit; new map
and save; a request is acted on once. In the window: the same through the buttons.
Screenshots (`make console-shots`: `mapper-exploring-*.png`, `mapper-done-1220x760.png`).

## Not proved here

The real console window (only offscreen), the real rover, and rover-bot's `roverslam` (its twin test is rover-bot's).

## Marking cells off limits (not built)

The explorer already treats cells "marked by a person as off limits" as occupied in its design, but nothing marks them.
From the console it would need: a layer `off_limits` (uint8, 1 = keep out) in the map's tiles, written by the robot,
not the console; a `MapCommand` kind `MAP_COMMAND_MARK_CELLS` with a list of rectangles or a polygon in the map frame
and a value (mark or clear); the robot's mapper applying it to the layer, saving it with the map, and the explorer's
planner reading it as no-go (it has `NoGo` capsules already); the console drawing the layer and a drag-to-mark tool
on the canvas with undo; and a rule for a map that is later corrected (a marked cell's frame moves with the
correction, so marks should be kept on stations or in the corrected frame).
