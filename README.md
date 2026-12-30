# HKUST Aero Team — UAS 2025–2026

## Overview

This repository contains the avionics and automation code developed by the HKUST Aero Team for the IMechE UAS Challenge 2025–2026.

The main purpose of this repository is to document and preserve the previous team's work, allowing future team members to understand, reuse and improve the existing avionics systems.

The aircraft's automation was implemented using ArduPlane, Lua scripting and Mission Planner.

## Main Systems

### 1. Water Pump Control

**File:** `UAS Code/pump/complete_pump_code.lua`

Controls the water pump through manual and automatic operation.

The pump has three operating modes controlled by an RC switch:

- **LOW:** Automatic operation using LiDAR and mission waypoints.
- **MID:** Pump OFF.
- **HIGH:** Manual pump ON.

In automatic mode, the script checks whether the aircraft is within a designated mission waypoint segment and below a predefined LiDAR distance threshold before activating the pump.

The waypoint indices, distance threshold and PWM values must be adjusted according to the new aircraft and competition requirements.

### 2. Flight Termination System (FTS)

**File:** `UAS Code/fts/complete_fts.lua`

Implements the Flight Termination System through ArduPilot Lua scripting.

The system monitors three potential triggers:

- Manual FTS activation through the RC transmitter.
- Loss of RC signal.
- Geofence breach.

When activated, the script attempts to stop the motor and water pump, and commands the control surfaces to their designated flight termination positions.

The script periodically monitors the trigger conditions and reports its status through Mission Planner.

The servo output mappings, RC-loss timing and reset behaviour must be reviewed against the current competition rules before reuse.

### 3. Waypoint Navigation

**File:** `UAS Code/circular_wp_nav.lua`

The main waypoint navigation script developed to generate flight paths around organiser-provided waypoints.

Instead of flying directly through each waypoint, the script generates three intermediate waypoints around the outside of each turn.

The script also:

- Preserves designated payload release waypoints.
- Preserves takeoff, landing and other mission commands.
- Generates pre-approach and final-approach waypoints for automatic landing.
- Updates the mission stored on the flight controller.

The generated mission must always be downloaded and inspected in Mission Planner before flight.

**File:** `UAS Code/waypoint_nav.py`

A standalone Python script used to develop and test the mathematical geometry behind circular waypoint generation.

It accepts waypoint coordinates and generates intermediate waypoints based on the incoming and outgoing flight directions.

**File:** `UAS Code/waypoint_navigation.lua`

An earlier prototype of the circular waypoint navigation system. Retained for reference and development history.


## Testing and Diagnostic Scripts

| File | Description |
|---|---|
| `test.lua` | Basic Lua scripting functionality test. |
| `test_fts_ground.lua` | Earlier FTS ground-testing script. |
| `test_fts_method_2.lua` | Alternative FTS testing implementation. |
| `rangefinder_test.lua` | Checks rangefinder availability. |
| `rangefinder_test2.lua` | Tests rangefinder data and distance readings. |
| `rangefinder_test3.lua` | Tests alternative rangefinder API functions. |

## Useful References

- [ArduPlane Documentation](https://ardupilot.org/plane/)
- [ArduPilot Lua Scripting](https://ardupilot.org/plane/docs/common-lua-scripts.html)
- [Mission Planner Documentation](https://ardupilot.org/planner/)
- [IMechE UAS Challenge](https://www.imeche.org/events/challenges/uas-challenge)