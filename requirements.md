# Robot management & control console

This document describes requirements for robot management software suitable for controlling both legged (biped) and wheeled (rover) robots. It should be extensible, but focus on terrestrial (not drones) applications.

MUST, SHOULD and MAY are used as in RFC 2119.

## Key functions

1. Allow monitoring and teleoperation by a human controller.

2. Record all telemetry and video for later analysis and playback in simulation.

3. Provide for AI agent control at a high level.

## Robot design

Robots are assumed to have the following control architectural layers:

1. Hardware - these are physical actuators and sensors. Motors, servos, switches, cameras, lidar/ultrasound, etc.

2. Firmware - controls the hardware and exposes an abstracted interface to the decision layer. High level commands include things like "move forward", "turn right 45degrees", etc.
   Firmware MAY have some level of automatic reaction control loop, for example to maintain balance, avoid obstacles, etc. A human equivalent would be reflexes or subconscious reactions.
   Reflex loops MUST run on the robot's own microcontroller with a bounded loop time, MUST NOT depend on the bus or any off-board process, and MUST measure and publish deadline misses. An RTOS is REQUIRED only where more than one periodic loop shares a processor.
   Note that not all sensors are controlled by firmware (e.g. cameras)

3. Decision - higher level processes to determine what motions should be taken to achieve the commanded objective. For example, where should the robot move? What is the object being perceived by sensors, etc. As much as possible, decision software SHOULD run locally on the robot but MAY run offboard on a more powerful CPU.

4. Command - sets the robot's objectives.

Firmware accepts commands at up to three levels. The console MUST cover the first and SHOULD carry the second; the third stays in each robot's own tools.

1. Intent: the high-level command (velocity, heading, posture).
2. Scripted motion: poses and tracks the firmware plays, including its text command line.
3. Maintenance: calibration, register writes, flashing.

## Safety and authority

- A robot MUST stop safely when commands stop arriving, with the timeout enforced in firmware. No bus component may generate or sustain a command stream on a controller's behalf.
- STOP MUST be accepted from any participant at any time and MUST NOT depend on holding control.
- Every robot MUST define a HOME state: a known, safe initial state it can be commanded to from anywhere in its normal range (the rover: motors stopped, camera pan at 0, straight ahead; the biped: its home pose). HOME is a motion command: unlike STOP it MUST be accepted only from the controller holding control, and not while a stop is latched.
- Limits (speed, range of motion, stand-off, low battery) MUST be enforced in firmware, so nothing on the bus can override them.
- At most one controller commands a robot at a time. Control is taken explicitly and its holder is published. A human always pre-empts an agent.
- An agent MAY drive without a human at the controls and without a command console running; that a human can pre-empt is enough.
- Robots SHOULD have a hardware off or emergency-stop switch.
- Membership of the lab network is sufficient authorisation for now.

## Architecture

A publisher/subscriber model is desirable.

- Each robot has an adapter that speaks the firmware's own protocol on one side and the bus on the other. Firmware does not need to speak the bus protocol. The adapter runs on the robot's onboard computer.

- Through its adapter, firmware is responsible for publishing sensor events, including the robot's current state. Other sensors (camera) may publish other events.

- Controllers (either manual or agentic) publish command events and display current state from the telemetry events.

- Logger records all published events for later analysis and simulation. Events will include:

  - Robot state (servo positions, voltages, currents, etc.) information

  - Sensor readings (ultrasound, video, etc.)

  - Command messages, including an agent's requests

  - External sensor data (e.g. video from offboard cameras recording robot motion)

- Simulator can function as the firmware in a virtual environment. Every robot ships a simulated twin that speaks its firmware's protocol.

### Identity and description

- Every topic is namespaced by robot, and a console can discover the robots present.
- Each robot has a description: joints and actuators with limits, sensors, cameras, command channels and their ranges, its HOME state, states, and a model for display. It is derived from CAD, kept in the robot's git repository, and set up once. The robot reports which commit it was built from.
- Message schemas are kept in git. Every recording carries its schemas and the commit they came from, so it stays readable after messages change.

### Time

- Every participant MUST synchronise to one time source (the lab's NTP service) and publish its sync state.
- Each message MUST have a timestamp taken at the source, so that observations can be correlated and replayed later. The logger adds the time of receipt. A message from an unsynchronised source is recorded and marked.
- Simulated sessions record both simulation time and wall time.

### Log data

- A session has a start, an end, a label, notes, and the metadata needed to interpret it: firmware and schema commits, calibration, robot description, clock states.
- Recording stops after about 3 minutes without activity, so idle commands and video do not fill the disk. It resumes on the next activity.
- If recording is not available the operator (or agent) MUST be told. It is not otherwise enforced.
- Recorded data stays out of git, except small examples for documentation.
- Existing recordings SHOULD be importable.

### Video

- Each frame MUST carry a capture timestamp from the same clock as telemetry, so that each bus event can be displayed alongside the nearest frame. A camera that cannot provide one is recorded with its timing error stated.
- Video need not travel on the bus, so long as it can be correlated with bus events later.

### Playback

All three are wanted:

1. Show recorded motion on the robot model at a selected time.
2. Re-send recorded commands to the simulator.
3. Compare the simulator's response with the recording.

## Subsystems

Each robot is assumed to have dedicated processing capability such as a RaspberryPi (onboard), which may be assisted by a more powerful off-board processor (e.g. desktop GPU).

"Lab server" and "command console" are functions, not machines. They can run on the same machine or on separate ones. The command console need not be present, for example when an agent is driving.

### On robot

- Everything required to make basic moves and avoid obstacles. This includes:

  - The robot's adapter and its connection to the bus

  - Basic perception (e.g. optical flow tracking, lidar processing, etc.)

### Off-board (lab server)

- All logging infrastructure, simulators, disk persistence, management of off-robot cameras.

- Any fusion of sensor data and commands to coordinate robots.

### Command console (laptop)

- Human interface, including display of robot's current state

- Provides remote control interface via keyboard and/or game controller.

- Multiple command consoles (1 per robot) MUST be supported on a single laptop in separate windows, connecting game controller as required.

- A console window is one connection for its whole life. What a new window connects to is chosen when it is created, never by re-pointing a window attached to a robot.

### Agent interface

- Gives an AI agent the robot's state, camera frames and high-level commands, under the rules in Safety and authority.
- MUST work with local models running on the server, desktop or laptop as well as hosted ones. With a hosted model, any frame the agent looks at leaves the network.

# Command console UI

Note that this section is underspecified and open to suggestions.

The console is a native application. No web UI.

The console is written in Python. Every unhandled exception MUST be caught and logged, and a stack trace not seen before is filed as a GitHub issue.

The console MUST always launch from the main checkout. It expects the robot codebases in adjacent directories, and its launch command builds what it needs from them.

Windows: 1 per robot, each a separate process. Optional window for external cameras

New Connection (⌘N, and a button in Setup) lists everything the laptop could attach a window to — robots found on the network, simulators running on the laptop, a new simulator for each robot that has one, and a host typed by hand — and opens the choice in a new window. The window it was opened from keeps its robot: opening the dialog or a new window sends nothing to that robot, and STOP keeps working while the dialog is open. Started without a robot, the console opens this chooser first.

Always visible: robot state, stop, home, who holds control, link age, battery, faults, and whether recording is running. The console MUST offer HOME beside STOP, as a distinct action, and show when the robot is at home.

A game controller is bound to one window explicitly, and the window shows which controller drives it.

Tabs:

1. Current state. Show robot schematic highlighting motors/servos currently active, depicting servo angles as appropriate. Include other current indicators like battery voltage. When moving servos also show the commanded position overlaid in another color.
   In another frame, show the perceived environment with all available conclusions. This could be labeled objects, distance measurements, etc.

2. History: Show position over time graphs for all actuators, with a customizeable window. Another pane should show all message bus messages for the same timeframe, filterable by message type. The inspiration here is Grafana. A final frame in this view should show the position and activation of the robot at the selected time. The same view serves live data and a recorded session.

# Testing

The console MUST be testable without hardware: an operator drives each robot's simulated twin with the game controller, and automated tests check the console's safety rules on the wire against the twin. The operator can start the twin from any console window (New Connection → New simulator); it opens in a window of its own.

# Prerequisites

Before building our own solution, research to discover what open source tools may already exist. We seek to avoid reinventing a solution, but not at the expense of significant new complexity. (Done: see plan.md §1.)

# References

1. https://github.com/tomwhipple/biped-robot

2. https://github.com/tomwhipple/rover-bot

3. https://www.ros.org/

4. https://ardupilot.org/
