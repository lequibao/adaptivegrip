# Engineering log

Chronological record of decisions, discoveries and open items. Hardware entries say **[bench]** when measured on
the real board; everything else was established from documents, packs or the host simulation.

## 2026-11-08 — project start, research, core implementation

**Workspace.** Empty repository plus the brief. No Renesas tooling installed; MinGW GCC 15.2, CMake 3.30, Ninja,
Python 3.13 and two GNU Arm Embedded toolchains (14.2 under the MCUXpresso tools, 14.3 inside STM32CubeIDE) are
available, plus J-Link V8.44/V8.72.

**Toolchain decision.** Running the Renesas RA Smart Configurator installer was blocked by the session's permission
policy (downloaded executable). Instead `tools/fspgen.py` generates the `ra_cfg` headers from the FSP pack module
descriptions (the same XML RASC uses, including its FreeMarker conditionals) and `tools/fetch_fsp.py` assembles
the `ra/` source tree from the packs. FSP 6.6.0 turned out unusable without RASC: its pack ships only a two-line
`fsp.ld` that includes a generated `fsp_gen.ld`, and its BSP needs a generated `bsp_linker_info.h` memory-init
table. The port therefore builds against **FSP 5.4.0**, the version of Renesas' own FPB-RA6T3 quickstart, whose
full static `fsp.ld` is reused with a hand-written `memory_regions.ld`. Driver APIs used here are identical in
5.4 and 6.6. Consequence: anyone can regenerate the configuration without the GUI, but the project is not an
e2 studio project (it can be imported as a CMake project, or the configuration reproduced in RASC from
`docs/hardware.md`).

**Research (5 tracks, report in `reports/`).** Key facts that changed the design:
- RA6T3 timers are GPT16E (16-bit), six channels, all with dead time and A/D start request; one ADC unit with three
  sample-and-hold circuits and three PGAs on AN000-AN002; SCI version 1 (`r_sci_uart`), no VCOM on the FPB.
- The PGA pseudo-differential mode (gain 2.333, ±0.4 V) takes the 100 mΩ shunt directly for ±4 A: no external
  current-sense amplifier. Dedicated CSAs (INA240 etc.) have minimum gains of 20 and would saturate at 0.8 A.
- Every back-EMF method is blind below roughly 1 rev/s (stepper) or 5–20 % rated speed (PMSM). Standstill angle
  requires saliency, and a hybrid stepper's inductance modulation is <1 %. Hence: synchronous drive with the
  commanded angle as position reference, back-EMF load angle while moving, incremental tracking at standstill.
- For a current-regulated stepper the contact signature is a load-angle jump, not a current rise.
- A 50-pole-pair stepper bounds the open-loop position error to one full step before step loss, versus ~20°
  mechanical for a low-pole-count BLDC in I/f: the main argument for the stepper as the default path.

**Design decisions in the core.**
- One d/q current regulator for both motor types (stepper α/β = phase A/B).
- The gripper never relies on an absolute rotor angle at zero speed. Contact: fast-loop reflex (load angle ≥ target
  or back-EMF collapse) freezes the field within ~3 ms. Loading: quasi-static field steps while the flux odometer
  (∫e dt) tracks rotor motion; stop at the target load angle. Compliance: current step, odometer displacement,
  magnetic spring Kt·I·pp·cos δ removed analytically, friction estimated from the free approach.
- Stepper I/f damping: field-speed correction = −gain × high-passed load angle (not speed), bounded offset so the
  position reference cannot drift. Simulated detent torque still produces visible speed ripple at 3 rad/s; this
  is expected physics, not a loss of synchronism.
- BLDC closed-loop sensorless speed control is implemented and tested in simulation but **off by default** for the
  approach (`control.closed_loop_approach`): the observer PLL lag (tens of ms) is exactly wrong at contact, and the
  small rotor inertia makes the speed loop fragile. The observer still runs and publishes the angle.

**Simulation findings (host plant model).** 227 checks pass. Observed and fixed on the way: slow-loop contact
reaction let a stiff object slip poles (fixed by the fast-loop reflex); the compliance probe under-read because the
odometer started at the next slow tick (fixed: odometer start captured in the fast loop at the latch); the
dynamic load-angle estimate overshoots by +0.3–0.5 rad at an impact (seed is bounded to the target band;
residual ±0.3 rad electrical is the accuracy of the standstill tracker); friction/detent at low current eat a
large part of the probe torque (defaults raised to 0.6 A approach, 0.3 A probe step).

**Build results (2026-11-08, no hardware).** Host: 227 checks pass, `ag_sim` runs a full enable/home/close/hold/
release cycle. Target (GNU Arm Embedded 14.2, FSP 5.4.0 sources): stepper variant 50.3 KB flash / 8.8 KB RAM,
BLDC variant 51.1 KB / 8.9 KB; both link with the static `fsp.ld` + `memory_regions.ld` (ID code region at
0x0100A120, 16 bytes). Only the .hex is produced: a raw .bin would span code flash and the option-setting memory.

**Defaults flagged UNKNOWN** (`status` prints them): shunt power rating, motor R/L (identified on target by
`ident`), Kt, pole pairs, gear ratio and finger geometry, PGA gain code. The current cap stays at 0.3 A until the
motor parameters are verified.

## Open items

- [ ] **[bench]** PGA differential-mode register sequence (`Pga_ConfigureDifferential`) and the offset after
      calibration; confirm 233 mV/A.
- [ ] **[bench]** GTETRGA pin-function group for P105 (`IOPORT_PERIPHERAL_GPT0` assumed).
- [ ] **[bench]** Dead time (BLDC) and the minimum low-side window at 95 % duty with the chosen driver.
- [ ] **[bench]** Approach speed vs. back-EMF floor for the real motor (`bemf_speed_floor_rad_s`).
- [ ] **[bench]** Contact threshold tuning (`load_thr`, `bemf_thr`, `conf_thr`) on foam / bottle / block.
- [ ] Hardware over-current comparator (ACMPHS2 on the PGA output → POEG) — software trip and nFAULT only so far.
- [ ] USB CDC telemetry (the MCU's USB FS pins P814/P815 are not on a fitted connector per the board manual).
- [ ] Motor-only slip inference stays experimental and disabled.
- [ ] `fsp_gen.ld`-dependent BSP features (none needed today) if FSP is moved beyond 6.6.0.
