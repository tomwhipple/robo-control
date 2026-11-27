# Robot management & control console

This document describes requirements for robot management software suitable for controlling both legged (biped) and wheeled (rover) robots. It should be extensible, but focus on terrestrial (not drones) applications.



## Key functions

1. Allow monitoring and teleoperation by a human controller.

2. Record all telemetry and video for later analysis and playback in simulation.

3. Provide for AI agent control at a high level.
   
   

## Robot design

Robots are assumed to have the following control architectural layers:

1. Hardware - these are physical actuators and sensors. Motors, servos, switches, cameras, lidar/ultrasound, etc.

2. Firmware - controls the hardware and exposes an abstracted interface to the decision layer. High level commands include things like "move forward", "turn right 45degrees", etc. 
   Firmware MAY have some level of automatic reaction control loop, for example to maintain balance, avoid obstacles, etc. A human equivalent would be reflexes or subconscious reactions. 
   Firmware loops MUST use RTOS hard deadlines to manage task scheduling and MUST run locally on the device. 
   Note that not all sensors are controlled by firmware (e.g. cameras)

3. Decision - higher level processes to determine what motions should be taken to achieve the commanded objective. For example, where should the robot move? What is the object being perceived by sensors, etc. As much as possible, decision software SHOULD run locally on the robot but MAY run offboard on a more powerful CPU.

4. Command - sets the robot's objectives.

## Architecture

A publisher/subscriber model is desirable. 

- Firmware is responsible for publishing sensor events, including the robot's current state. Other sensors (camera) may publish other events.

- Controllers (either manual or agentic) publish command events and display current state from the telemetry events.

- Logger records all published events for later analysis and simulation. Events will include:
  
  - Robot state (servo positions, voltages, currents, etc.) information
  
  - Sensor readings (ultrasound, video, etc.)
  
  - Command messages
  
  - External sensor data (e.g. video from offboard cameras recording robot motion)

- Simulator can function as the firmware in a virtual environment. 

### Log data

Each message MUST have a timestamp so that observations can be correlated and replayed later. 

### Video

Video SHOULD be timestamped so that each bus event can be displayed alongside the nearest frame.

## Subsystems

Each robot is assumed to have dedicated processing capability such as a RaspberryPi (onboard), which may be assisted by a more powerful off-board processor (e.g. desktop GPU).

### On robot

- Everything required to make basic moves and avoid obstacles. This includes:
  
  - In memory pub/sub (perhaps Redis)
  
  - Basic perception (e.g. optical flow tracking, lidar processing, etc.)

### Off-board (lab server)

- All logging infrastructure, simulators, disk persistence, management of off-robot cameras.

- Any fusion of sensor data and commands to coordinate robots.

### Command console (laptop)

- Human interface, including display of robot's current state

- Provides remote control interface via keyboard and/or game controller.

- Multiple command consoles (1 per robot) MUST be supported on a single laptop in separate windows, connecting game controller as required.

# Command console UI

Note that this section is underspecified and open to suggestions. 

Windows: 1 per robot. Optional window for external cameras

Tabs:

1. Current state. Show robot schematic highlighting motors/servos currently active, depicting servo angles as appropriate. Include other current indicators like battery voltage. When moving servos also show the commanded position overlaid in another color. 
   In another frame, show the perceived environment with all available conclusions. This could be labeled objects, distance measurements, etc.

2. History: Show position over time graphs for all actuators, with a customizeable window. Another pane should show all message bus messages for the same timeframe, filterable by message type. The inspiration here is Grafana. A final frame in this view should show the position and activation of the robot at the selected time.

# Prerequisites

Before building our own solution, research to discover what open source tools may already exist. We seek to avoid reinventing a solution, but not at the expense of significant new complexity.

# References

1. https://github.com/tomwhipple/biped-robot

2. https://github.com/tomwhipple/rover-bot

3. https://www.ros.org/

4. https://ardupilot.org/


