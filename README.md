# AdaptiveGrip — motor-sensed adaptive gripper on the Renesas FPB-RA6T3

A single-finger gripper whose motor is both actuator and sensor: object contact, grip load and object compliance are
inferred from the phase currents and from the drive's own electrical behaviour. No load cell, no tactile sensor, no
Hall sensors, and no encoder in the control loop. The motor is a small 3-phase brushless gimbal motor on a driver
board with its own current-sense amplifiers.

The brief this implements is in [docs/brief-adaptivegrip.md](docs/brief-adaptivegrip.md). The research behind the
algorithm choices is in [reports/Sensorless gripper motor control RA6T3.md](reports/Sensorless%20gripper%20motor%20control%20RA6T3.md)
(notes per topic in `research_notes/`).

## What is here

| Path | Content |
|---|---|
| `firmware/src/` | Portable core (C11, no vendor headers): d/q current control, synchronous (I/f) field drive, back-EMF load-angle estimator, friction map, contact reflex, object verdict from the load rise, gripper state machine, command/telemetry, faults. |
| `firmware/port/ra6t3/` | FPB-RA6T3 port on FSP 5.4.0 (the version Renesas' own FPB-RA6T3 example uses; its static linker script is reused): GPT three-phase PWM, ADC with sample-and-hold triggered at the carrier trough, POEG kill path, quadrature counter for the reference encoder, console through the debug probe (RTT), AGT tick. Generated configuration headers, vector table, pin table, linker scripts, CMake. |
| `firmware/port/host/` | Host HAL with a motor + object plant model so the whole control chain runs and is regression tested on a PC. |
| `tests/` | 1038 checks: math, current scaling, configuration, contact detection, compliance, motor-level simulation, full gripper cycles on rigid and soft objects, fault path. The grip cycles run on a simulated reference motor with 50 pole pairs (`Sim_ReferenceMotor`), not on the 2804 of the bench. |
| `tools/` | `fspgen.py` (FSP config headers from the pack XML without the GUI), `fetch_fsp.py` (download/assemble FSP sources), simulation and experiment runners; bench tools through the board's own debug probe: `flash.py`, `rtt_console.py` (console and logging), `contact_dump.py` (what happened around each contact), `fmap_dump.py` (the learned friction map, position by position), `trace_dump.py` (current loop), `stack_mark.py`, `make_grab_figures.py` (results page), `live_display.py` (live page for an audience: state, verdict of the last grab, load angle), `thermal_hold.py` (winding temperature rise during a long hold), `soak_test.py` (unattended close/release cycles with every cycle checked), `friction_probe.py` (how much current it takes to turn the mechanism). |
| `mechanism/finger/` | The printed single-finger mechanism (30:1 spur gears): FreeCAD script, printable files, assembly. Build the firmware for it with `-DAG_MECHANISM=finger30`. |
| `docs/` | [hardware.md](docs/hardware.md) wiring and pin tables, [bringup.md](docs/bringup.md) step-by-step procedure, [engineering-log.md](docs/engineering-log.md). |

## How it works (short)

1. **Current sensing** — the driver's three current-sense outputs (0.15 V/A, 5.4 mA/LSB) go to the RA6T3's
   sample-and-hold inputs and are sampled simultaneously at the PWM trough. Offsets are calibrated at every
   enable.
2. **Current control** — d/q PI regulators with decoupling and voltage-vector limiting, 20 kHz.
3. **Drive** — synchronous field ("I/f" / current-regulated microstepping): the commanded field angle is the
   position reference; as long as the rotor stays within one load angle the position is known without any sensor.
   A back-EMF-based damping term removes the open-loop resonance.
4. **Motor as sensor while moving** — the voltage model in the commanded frame gives the load angle δ and the
   ratio of actual to expected back-EMF; contact and stall show up within a millisecond.
5. **Contact reflex** — the fast loop freezes the field the moment the load angle reaches its target or the rotor
   stalls, before a pole can slip (a reaction in the slow loop would come too late).
6. **Friction map** — the first close after an enable, with nothing in the way, learns the load angle the
   mechanism alone produces along its travel. Contact and object are then judged on what comes on top of that.
7. **Compliance** — between the load angle leaving the learned level and the stop, the field keeps advancing.
   Taking off the part that only winds up the motor's magnetic spring leaves how far the object gave way while
   the torque built up → relative object compliance in rad/A (soft / medium / rigid).
8. **Hold** — the field stays where it stopped and the current is set by the class. Nothing is measured after
   the stop.

What is **not** claimed: anything about the rotor at zero speed (the grip is not supervised after the stop),
force in newtons unless Kt and the mechanism geometry have been measured (`verify_motor`, `verify_geometry`),
and slip detection.

## Build

Host tests (MinGW/GCC or any C11 compiler, CMake ≥ 3.20):

```bash
cmake -S . -B build/host -G Ninja -DCMAKE_BUILD_TYPE=Debug
```
```bash
cmake --build build/host && ./build/host/ag_tests
```

Target (GNU Arm Embedded 12–14; one is bundled with STM32CubeIDE and the MCUXpresso tools):

```bash
python tools/fetch_fsp.py
```
```bash
cmake -S firmware/port/ra6t3 -B build/ra6t3 -G Ninja -DCMAKE_BUILD_TYPE=Debug -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake -DARM_TOOLCHAIN_DIR="<arm-none-eabi bin dir>"
```
```bash
cmake --build build/ra6t3
```

`-DAG_BOARD_SIMPLEFOC_MINI_V2=ON` is the preset for the bench set-up in use: a SimpleFOCMini v2 with a 2804 gimbal
motor ([docs/hardware.md](docs/hardware.md)); add `-DAG_SENSE_SWAP_VW=ON` for the wiring as built and
`-DAG_MECHANISM=finger30` for the finger. Flash with
`python tools/flash.py <build dir>` (J-Link, device `R7FA6T3BB`, SWD, probe selected by serial).
Telemetry and commands run through the debugger with `python tools/rtt_console.py` (no adapter needed).

## Commands

`enable disable home open close hold release status faults clear_fault ident set_current <A> set_torque <Nm>
set_speed <rad/s> set_force <N> telemetry on|off|header set <param> <value> get <param> params verify_motor
verify_geometry enc [zero|scan] ctrace [clear] learn fmap [clear] jog <rad> isr help`. `set_force` is
accepted only once the force estimate is meaningful. `learn` and `fmap` belong to the friction map of the
finger mechanism (see [bringup.md](docs/bringup.md), section 1d).

## Status

State on 2026-11-25. Everything compiles for the host and the 1038 checks pass, including simulated grip cycles.

**Working on hardware** (FPB-RA6T3, SimpleFOCMini v2, 2804 gimbal motor, 15 V, the printed finger of
`mechanism/finger/`):

- Clock tree, 1 kHz tick, the 20 kHz PWM-triggered ADC and current-loop interrupt (33 µs as a rule, 43 µs at
  most, of the 50 µs period), console through the debug probe.
- Current loop, motor identification and synchronous moves, checked against the motor's quadrature encoder. The
  load-angle estimate agrees with the encoder within about 0.15 rad under load.
- The grip cycle from the board's button: enable, a learning pass that maps the mechanism's own friction, close,
  stop on contact, hold, release. A close on nothing ends with "no object detected".
- The verdict on LED2 (steady = rigid, blinking = soft). With two rigid and two soft blocks, three grips each,
  the rigid ones read 5.3 to 13.4 rad/A and the soft ones 16.8 to 41.1; the limits are 15 and 16. In the check
  run after that, seven of eight grips got a verdict and none was wrong.

**Known limits**

- The two classes come close: the highest rigid reading so far is 14.7 rad/A and the lowest labelled soft one
  16.8; one grip that was not labelled, most likely a soft block, read 16.0. Between the limits LED2 stays dark.
  One soft block reads lower on every grip that follows directly (41, 25, 17), so the same soft object should
  not be gripped twice in a row.
- Only blocks have been tried, and no soak test with objects has been run on the finger.
- Nothing is sensed at standstill: the motor's back-EMF is too small for it. The verdict comes from the load
  rise during the approach, and the grip is not supervised after the stop.
- Force is not given in newtons.

**Removed on 2026-11-25**, because they never ran on hardware: the bipolar stepper with its two H-bridges (board
port, portable core and simulation), the shunt/PGA current path, the 6-PWM option, the AS5600 driver and the UART
console on D0/D1. The firmware drives one kind of motor, a three-phase one, on one kind of power stage.

**Also removed on 2026-11-25**, because they did not work on this motor or were never used on it: sensing at
standstill (a flux odometer, loading the object in field steps, a compliance probe by current step, a slip
indicator) and the flux observer with its sensorless closed loop. The standstill parts worked in simulation
and failed on the bench on 2026-11-22; the engineering log has both.

A printed screw vise was the first mechanism and was dropped on 2026-11-25; see
[docs/hardware.md](docs/hardware.md). The procedure for the bench is in [docs/bringup.md](docs/bringup.md), the
dated record and the open items in [docs/engineering-log.md](docs/engineering-log.md).

## Licence

MIT, see [LICENSE](LICENSE). It covers the firmware, the tools, the documents and the finger mechanism of this
repository. The one file that is not this project's own is listed below with its own licence.

## Third-party material

- **Renesas FSP 5.4.0** (BSD 3-Clause) is not in this repository: `tools/fetch_fsp.py` downloads it into
  `firmware/port/ra6t3/ra/`. One file of it is kept here, the static linker script
  `firmware/port/ra6t3/script/fsp.ld`, with its licence beside it
  ([LICENSE-Renesas-FSP.txt](firmware/port/ra6t3/script/LICENSE-Renesas-FSP.txt)). The headers in
  `firmware/port/ra6t3/ra_cfg/` are generated by `tools/fspgen.py` from the module descriptions of the FSP pack.
- **SEGGER J-Link** software is needed for flashing and for the console; it is not included. The console code on
  the target (`firmware/port/ra6t3/src/rtt_console.c`) is written for this project and speaks the RTT protocol.
- **Tiny Vise Clamp** by VC Design (<https://printables.com/model/1562871-tiny-vise-clamp>) was the first
  mechanism tried. Its licence does not allow redistribution, so none of its files are here.
- The printed finger in `mechanism/finger/` is this project's own design, generated by a FreeCAD script.
