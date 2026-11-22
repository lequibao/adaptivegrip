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

## 2026-11-22 — first power-up of the FPB-RA6T3, Phase 1

**Probe [bench].** The board's on-board debugger is J-Link OB-RA4M2, S/N 1088415565. Other J-Links live on the same
bench, so every J-Link call now selects it with `-USB 1088415565` (an unpinned call reached a different target
first). J-Link V8.72 updated the OB firmware on first connect (May 2022 → Jul 2025 build); after the update the
probe enumerates as USB PID 0x0101 instead of 0x0105 (the CDC interface it showed before, without a driver, is gone).

**Factory image [bench].** Code flash (256 KB) and the option-setting block 0x0100A100–0x0100A2FF were read out
before the first program and kept in `.tools/backup/` (not in git). The option bytes on the virgin part were
OFS1_SEC = 0xFFFFFDFF, everything else 0xFF, which is exactly what our image holds: J-Link skips that bank
("contents already match") and the ID code stays all-FF (unlocked).

**Phase 1 result [bench], read over SWD while running.** `SystemCoreClock` = 200 000 000; the AGT tick advances
2006 counts in a 2 s J-Link sleep (1 kHz); the UART transmit ring drains (telemetry is being sent); gripper state
DISABLED; no hardware trip; POEG0 holds the outputs off. Not checked yet: LED1 by eye, the UART on a terminal
(no adapter wired to D0/D1 yet).

**Bug found and fixed [bench]: the current loop never ran.** The ADC scan-end counter stayed at zero. GPT1 was
counting and issuing its A/D start request (GTINTAD.ADTRAUEN = 1, GTADTRA = 4) and the ADC was armed
(ADCSR.TRGE = 1) with ADSTRGR.TRSA = 0x13 ("GTADTRA1 direct"), but that code belongs to the RA6T1 and does nothing
on the RA6T3, whose ADC only takes timer triggers through the ELC. Writing ELSR8 = 0x0D4 (GPT1_AD_TRIG_A → ADC0),
ELCR = 0x80 and TRSA = 0x09 over SWD started the scans immediately. Now in the source (`hal_data.c`: ELC link and
`ADC_START_SOURCE_ELC_AD0`; `hal_ra6t3.c`: `R_ELC_Enable`). After reflashing: 40118 scans per 2006 ticks =
20.0 kHz. The host simulation could not have caught this: it does not model the trigger path.

**ADC with nothing wired [bench].** AN000–AN002 (PGA) and AN004/AN005 all float near 2716 counts (2.19 V), so
nothing can be said about the PGA yet; ADPGACR = 0x9EEE and ADPGADCR0 = 0x0999 read back as written.

**Console without a UART adapter.** The two FTDI adapters on the PC belong to another jig and are off limits, and
the on-board debugger has no VCOM, so the console now also runs over the debug probe: `rtt_console.c` implements
the RTT control block (one up, one down channel), the HAL mirrors UART output to it and merges its input, and
`tools/rtt_console.py` drives it through J-Link Commander's telnet port. Telemetry and every command were
exercised this way **[bench]**.

**Bug found and fixed [bench]: `status` crashed the firmware.** The first `status` over the console locked the
core in HardFault with MSP == MSPLIM: the 1 KB main stack (FSP default) overflowed. It would have happened over
the UART as well. Stack raised to 4 KB (`bsp_cfg.h`, override recorded in `fsp_overrides.json`); the HAL paints the
stack at start-up and the high-water mark after `status`/`params`/`help` in DISABLED is 1140 B (28 %). To be
re-measured with the motor running (FPU frames from two nested interrupts).

**Fault trap added [bench].** A HardFault used to leave the PWM as it was (FSP default handler loops; a stack
overflow locks up before any C handler). `fault_trap.c` now resets MSP, forces the outputs off through POEG0, drops
the enable pin, stores CFSR/HFSR/PC/LR in `g_fault_record` (`.noinit`) and blinks LED2. Tested by jumping to an
invalid address over SWD: record 0xFA17C0DE, CFSR = 1 (IACCVIOL), HFSR = FORCED, PC = the bad address; normal
operation after reset. Not yet tested with the outputs enabled.

**Bug found and fixed: microsecond time base.** `AG_HAL_TimeUs()` was `DWT->CYCCNT / 200`, which wraps every
21.47 s and is not a modulo-2^32 value, so any time difference taken across the wrap was garbage (odometer latch
timing in `gripper.c`) and `t_ms` jumped back to 0. It now accumulates whole microseconds from cycle deltas and
wraps at 2^32 µs. Remaining wart: `t_ms` in the telemetry wraps after 71.6 minutes.

**Hardware on hand (as told 2026-11-22).** One DRV8316 board (BLDC), two L298N boards (stepper), loose 100 mΩ
resistors; motor data to follow. See `hardware.md` for what each needs. In short:
- DRV8316: three half-bridges with current-sense amplifiers built in, so no shunts and no PGA. New build option
  `-DAG_SENSE_EXTERNAL_CSA=ON` (with `-DAG_MOTOR_BLDC=ON`) leaves the PGA off and scales for the amplifier gain
  (default 0.15 V/A, `-DAG_CSA_V_PER_A`); sign via `-DAG_CSA_POLARITY`. Builds; untested on hardware.
- L298N: bipolar bridges, one sense pin per bridge, large and current-dependent voltage drop. Usable for the
  stepper but the weakest link for motor-as-sensor work; needs firmware that does not exist yet (below).

**BLDC set-up fixed (same day).** The BLDC driver is a SimpleFOCMini v2 (DRV8316, 3x PWM, 150 mV/A low-side
amplifiers, `VCC/11` supply sense, no fault pin) and the motor a 2804 hollow-shaft gimbal motor with AS5600
(7 pole pairs, 2.3 ohm, 0.86 mH, 0.0035 Wb, 1 A maximum, datasheet values). Facts and wiring in `hardware.md`
set-up A, steps in `bringup.md` 1b. Firmware consequences, all behind build options so the generic defaults and
the simulation are untouched:
- `-DAG_BOARD_SIMPLEFOC_MINI_V2=ON` preset: BLDC, `AG_PWM_3X` (low-side PWM pins left Hi-Z), external amplifiers
  at 0.15 V/A, bus voltage from A3 x 11, motor profile `2804`.
- Zero-current calibration with the stage on (`offset_cal_stage_on`, 20 ms settle): the driver's amplifiers are
  off while it is disabled, so the old stage-off calibration would have averaged a dead signal. Tolerance widened
  to +/-100 mV at the pin because the zero follows the driver's reference, not ours.
- `ident` fails on a clearly negative current ("sense polarity reversed") instead of ramping on, and a failed
  identification now switches the stage off. The host test written for this showed why that matters: back in
  idle the current loop ran on the inverted measurement and the real current doubled within a millisecond.
- Motor profile currents sit at or below the 1 A maximum; approach and homing speeds are raised (12 and
  10 rad/s) so the back-EMF clears the resistive error floor (8.4 rad/s mechanical at 0.3 A for this flux).
- `tools/flash.py <build dir>` flashes any variant with the probe pinned.
Host suite: 243 checks. The preset build boots on the board with `motor=bldc`, `faults=0x0`; the driver is not
wired yet, so nothing beyond that is verified. Unknowns: sign of the CS outputs, what EN drives, the CS reference.

**First run with the driver and motor wired [bench].** Supply 12 V. Everything below was measured through the
RTT console, SWD register access and the new current-loop trace (`tools/trace_dump.py`).

*What the board does.* `VCC/11` reads 12.1 V with the driver awake (11.5 V asleep). EN low puts the DRV8316 to
sleep: the CS pins fall to about 0 V and come back to 1.658 V within 5 ms of EN going high. The zero level is the
same on all three (1.656-1.660 V), noise about +/-3 mV (+/-20 mA).

*Four firmware faults found and fixed, in the order they showed up:*
1. **Phase W never switched.** P205 was configured with the GPT0 pin-function group; every GTIOC output on this
   chip is in the GPT1 group (confirmed in the FSP pin mapping; only GTETRGA on P105 is GPT0). Symptom: with all
   phases "at 50 %" about 1.2 A circulated (0.6 / 1.2 / 0.6 A, summing to zero) and `enable` failed with
   `offset_cal`. `pin_data.c`.
2. **Every BLDC voltage was inverted.** `R_GPT_THREE_PHASE_DutyCycleSet()` takes the raw compare value (high time
   = period - compare), unlike `R_GPT_DutyCycleSet()`; the HAL passed the duty. With the current sign correct this
   made the current loop positive feedback: 1 A trip a few milliseconds after `enable`. `hal_ra6t3.c`.
3. **Sense polarity is +1 on the DRV8316**, not -1 as assumed: raising one phase to 60 % duty by hand raised that
   phase's CS output by 30 mV (+0.2 A) and lowered the other two by 15 mV each. Default changed.
4. **Sense phases V and W are crossed relative to the PWM phases** in the present wiring: the D6 output is
   measured on A2 and the Pmod2-7 output on A1. Handled with `-DAG_SENSE_SWAP_VW=ON` until the wiring is checked
   (either IN2/IN3 or CS2/CS3 are swapped against the table in `hardware.md`).

*Single-sample glitch on the current inputs.* Roughly once in tens of thousands of samples all three sense
inputs read about 0.2 V low (near 1.47 V whatever their level before) for exactly one sample: -1.2 A on every
phase at once, which violates Kirchhoff, so it is not current. EN is high and the PWM pins are in the normal state
at that instant; the bus-voltage channel of the same scan is only 0.5 % low. Origin not established (driver
outputs or the MCU's sample-and-hold; a scope on a CS pin would tell). It tripped the 1 A software limit within a
second of every `enable`. Defences, enabled for driver-integrated amplifiers only: the common-mode part of the
three readings is removed (`remove_common_mode`) and the software trip needs two consecutive samples
(`overcurrent_samples = 2`). After that: 25 s enabled with a glitch recorded and no trip.

*Results.* `enable`: calibration passes, idle current 0.10 A held. `ident`: 3.91 ohm / 1.08 mH and 4.00 ohm /
1.05 mH on two runs (datasheet 2.3 ohm / 0.86 mH; the measured resistance includes the driver and dead-time loss,
a multimeter reading of the winding would separate them). `home`: field rotated 1.53 rad at up to 7.8 rad/s with
0.25 A, no fault, stops cleanly without an end stop; the estimated back-EMF rose from 0.05 V at rest to 0.23 V at
7.8 rad/s (lambda x omega = 0.19 V expected), so the rotor followed. Not confirmed by eye or by the encoder.

*Rotation confirmed [bench].* The quarter turn of the first `home` went unnoticed (0.3 s). Repeated with the
homing range and speed changed at run time: five turns at 6.28 rad/s and twenty turns at 18.85 rad/s, 0.25 A, no
faults; the user saw the rotor turn. The back-EMF estimate averaged 0.154 V at 6.28 rad/s and 0.431 V at a mean
17.65 rad/s, against lambda x omega_e = 0.154 V and 0.432 V for 7 pole pairs and 0.0035 Wb, and 0.046 V at rest.
So the rotor is synchronous with the field, the pole-pair count and the datasheet flux (hence Kt = 0.0368 Nm/A)
hold for this motor, and the voltage model's back-EMF magnitude is right on average. It ripples within a turn
(0.07 to 0.22 V at 6.28 rad/s), which is the dead-time and resistance error the load-angle estimate has to beat.

*Reference encoder support added (same day, not yet wired).* `system/ref_angle.c` turns a shaft-encoder reading
into unwrapped angle, speed and the true load angle (field minus rotor, electrical) relative to a no-load zero,
detecting the encoder's counting direction from the first electrical turn. The HAL gained
`AG_HAL_RefAngleRead()` / `AG_HAL_RefAngleStatus()`; the RA6T3 port implements them with an AS5600 on a software
I2C bus (P101 SDA / P100 SCL, about 80 kHz, one read per 10 ms); the host port serves the simulated rotor, which
is how the sign conventions were checked (30 new checks: both counting directions, loaded shaft, no encoder).
Telemetry has four more columns (`enc_rad, enc_vel, delta_true, enc_ok`) and there is an `enc [zero]` command.
On the board with nothing wired: `enc` reports `present=0`, both bus pins idle high on the internal pull-ups,
no effect on the rest. Nothing from the encoder reaches the motor or gripper layers.

*Encoder wired, no answer yet [bench].* After the user wired the AS5600, `enc` still reports `present=0`. Added
`enc scan` (bus scan with a loopback self-check and rise-time measurement). Findings: both lines idle high, the
MCU pulls each one low and reads it back (`drive=ok`), rise time under 1 us, both lines return high even with the
internal pull-ups switched off (so an external pull-up exists, on the FPB or on the sensor board; no baseline was
taken before wiring), and no address acknowledges with the wires either way round. During one scan the lines
read low at idle, as if the sensor's supply was absent at that moment. The driver has never talked to a real
device, so a protocol fault on our side is not excluded, but the pin handling is verified (including the swapped
half-word order of the 16-bit PDR/PODR accesses on this chip, which the Renesas header already accounts for).
Next: check 3.3 V at the sensor and which header pins carry SDA/SCL.

*It is not an AS5600 on I2C: quadrature [bench].* The encoder board is labelled `VCC GND SDA SCL Z`. Nothing
acknowledged at any address 0x01-0x7F, with the wires either way round, nor on any other pair of free header
pins (`enc scan` now searches them). The clues that it was never a bus: rise time under 1 us, lines high with all
pull-ups off, idle levels that changed between scans. Proof: with the motor turning slowly the two lines stepped
through 00, 01, 11, 10. So the board drives push-pull A/B on its "SDA/SCL" pins (an MT6701-class chip in ABZ mode
would; marking not read). The I2C probing had been pulling those outputs low once a second for a while; no harm
seen, and it is off in the bench build now.

A photo of the board confirmed it afterwards: connector `GND, A/SDA, B/SCL, Z, VCC`, legends for IIC and SSI
pinouts, pads `VCC MODE B A GND`, a second connector `GND PUSH OUT VCC`, and the note "jumper open = ABZ mode,
shorted = SSI/IIC mode". MT6701 pin names; jumper open; 4.7 k resistors on the board. Details in `hardware.md`.

*Quadrature decoder.* `encoder_quad.c`: GPT5 in phase-counting mode on P101 (GTIOC5A) / P100 (GTIOC5B), four
counts per line, input filter on, no interrupt. Build option `AG_ENCODER_QUAD_CPR` (takes precedence over the
I2C driver; preset value 4096). Counts per revolution measured by commanding five turns: 31.09 rad of encoder
angle for 30.98 rad commanded at an assumed 4096, i.e. 4096 edges = 1024 lines. The count runs against positive
field rotation on this bench (`dir=-1`, detected automatically).

*Bug found and fixed [bench]: the clock stopped when the debugger detached.* The first encoder reading after a
move was one turn instead of five. `AG_HAL_TimeUs()` was built on DWT->CYCCNT, and the debug probe switches that
counter off when a debug session closes. Everything timed in the main loop (telemetry, heartbeat, encoder
polling) then stood still while the interrupt-driven control carried on, so the unwrap lost whole turns. The
clock is now counted in carrier periods by the ADC scan-end interrupt (50 us steps). Verified with the console
detached during a five-turn move: 31.23 rad measured for 31.27 commanded, polling at 100 Hz throughout.

*First measurement of the load-angle estimate against truth [bench].* Zero taken at rest with a 0.3 A hold,
then free rotor at 0.25 A:

    commanded   encoder speed (mean, rms ripple)   true load angle (mean, rms)   estimate (mean, rms)   back-EMF
    6.28 rad/s  6.29, 0.85 rad/s                   -0.04, 0.26 rad               not valid              0.151 V
    18.85       19.09, 0.18                        -0.28, 0.07                   -0.16, 0.03            0.468 V

The rotor follows the field at both speeds, with strong speed ripple at 1 rev/s. At 3 rev/s the estimate has the
right sign and order of magnitude and reads 0.13 rad (45 %) short; in voltage terms that is 0.06 V, about 6 % of
the resistive drop, so it is the dead-time and resistance error expected earlier, now quantified. After each move
the rotor came back to within 0.04 rad of the zero. A first version of this comparison was wrong by up to 0.5 rad
because it used the gripper's copy of the field angle (up to 4 ms old); it now takes the motor layer's snapshot.
Not done yet: the same comparison with the shaft braked, which is the case that matters for contact.

*Braked shaft, and a correction to the figures above [bench].* The free-running "truth" would not repeat
between runs (-0.28, -0.11, +0.28 rad at the same speed and current, with the rotor back on the zero at rest
every time). Cause: the comparison used `angle_cmd_rad`, the position reference, but the synchronous drive adds a
damping offset of up to +/-0.3 rad to it before applying the field, and the load-angle estimate is relative to
the applied angle. The motor state now also publishes `angle_applied_rad` and the reference module uses it. The
"estimate reads 45 % short" above came from that mismatch and does not stand.

With the applied angle, 18.85 rad/s, 0.25 A, user braking the rotor by hand:

    condition                     rows   true load angle   estimate   largest difference
    free running (9.5 s)          191    -0.13 rad         -0.19 rad  (ripple of both about +/-0.07, 20 Hz samples)
    braked (0.35 s before stop)     8    -0.69 rad         -0.70 rad  0.15 rad

Under load the estimate follows the truth within about 0.15 rad from -0.5 to -0.8 rad; free running it reads
0.06 rad high in magnitude. The firmware took the hand for the end stop: contact confidence rose from under
0.1 to 0.7 within one telemetry sample of the pinch and the homing move stopped 0.4 s after the braking began,
at a true load angle of about -0.8 rad, i.e. Kt x I x sin(0.8) = 6.6 mNm. Raising `conf_thr` did not prevent
that stop, so it came from the fast contact reflex, not from the slow confidence threshold. A lighter pinch in
an earlier run produced no visible change at all (speed 18.2-19.5 rad/s throughout), so the detectable torque
at this current lies somewhere between "light pinch" and 6.6 mNm; not quantified.
Limits of this measurement: one braking event, eight samples at 20 Hz, zero good to about +/-0.04 rad, and the
first electrical turn after `enc zero` shows meaningless values until the counting direction is found.

*First full grip cycle on hardware [bench].* No mechanism exists, so a virtual reduction was used: `set ratio
150` makes the 1.2 rad finger travel 180 rad at the motor, about 9 s at the 20 rad/s approach speed, and the
user's hand on the rotor played the object. `ident` first (lifts the 0.3 A cap).

Run 1, nothing in the way: APPROACH for 9.3 s, no false contact, then HOLD with "closed: no object detected";
`release` brought it back in 9.6 s. No faults.

Run 2, rotor grabbed 2.3 s into the approach:

    t (s)   state      what the encoder saw
    0.00    APPROACH   rotor follows, true load angle within +/-0.2 rad
    2.35    CONTACT    rotor stopped within one telemetry sample; true load angle +1.03 rad
    2.45    GRIP       loading, then current step 0.30 -> 0.45 A (compliance probe)
    2.95    HOLD       object = soft, compliance = 6.4 rad/A
    3.10    GRIP       "re-load", lasting until the release 12.8 s later

Contact detection and the stop work on hardware: the field froze with the rotor one radian (electrical) behind
it, which is the loading target, and nothing slipped up to that point.

Everything after the stop does not work on this motor, and only the encoder shows it:
- **The standstill tracker is fooled.** During the 12.8 s of GRIP the firmware advanced the field by 8.8 rad
  at the motor (61.6 rad electrical, more than nine electrical turns) in loading steps, each time concluding from
  the flux odometer that the rotor had followed. The encoder moved 0.03 rad net and stayed within 0.08 rad: the
  hand held the rotor and the field slipped pole after pole past it. Likely reason, not yet proven: the odometer
  integrates the back-EMF from the voltage model, and this motor's flux linkage is only 3.5 mV*s, so a
  voltage-model error of a few tens of millivolts (dead time, resistance; about 60 mV was inferred earlier)
  integrates to a full flux linkage within the 50-100 ms windows. The simulation's voltage model is exact, which
  is why it never showed this.
- **The compliance figure is wrong by more than an order of magnitude.** During the probe the encoder moved
  0.031 rad for the 0.15 A step, about 0.2 rad/A; the firmware reported 6.4 rad/A. Both happen to fall on the
  "soft" side of the threshold, so the label means nothing here.
- **HOLD never settled.** After the probe the hold current for the class differs from the probe current, which
  requests a re-load; the re-load ran the probe again, which stepped the current again, and so on for ever.
  The simulation does the same once it is asked whether HOLD lasts (new check in `test_gripper_sim.c`); the old
  tests only looked for HOLD being reached. Fixed: one probe per grip (`probe_done`). 284 checks pass. Not
  re-run on the bench.

What this means: approach, contact detection and stopping are real on this hardware; quasi-static loading and
the compliance estimate need either a much better voltage model at standstill or a different principle
(for instance a small injected oscillation and its measured current response), and until then the grip after
contact should simply hold the frozen field at a chosen current.

*Consequence for the application.* With 3.9 ohm and 3.5 mWb the back-EMF only clears the resistive uncertainty
above about 100 rad/s electrical (14 rad/s at the motor). The load-angle estimate was not valid during the homing
move (`angle_valid=0`). Motor-as-sensor contact detection with this motor needs either a reduction (motor fast,
finger slow) or a better handle on the resistive term. Profile speeds raised to 20 / 16 rad/s meanwhile.

*Tooling added.* Current-loop black box in the HAL (last 256 samples with pin states and bus voltage, frozen at
stage-off or 96 samples after an impossible sample) and `tools/trace_dump.py`. Host suite: 252 checks.

Earlier notes from the same day, before the parts were named:
- `config.c` selects `AG_SENSE_INLINE_BIDIRECTIONAL` for the stepper while `hardware.md` describes low-side
  per-leg shunts; an in-line phase shunt cannot be wired to the PGA (it rides on the bridge output voltage).
- An IN1–IN4 bridge IC normally exposes one sense node per bridge (common return). That is
  `AG_SENSE_BRIDGE_RETURN_UNSIGNED` with quarter-period sampling, and the RA6T3 HAL ignores
  `ag_hal_init_t.sample_point`: the ADC trigger is fixed just past the trough, where such a shunt carries no
  current. Target support for that topology is still to be written.
- A 3-PWM board needs only the three high-side signals (P409, P113, P205); phase-current sensing depends on
  whether the board has low-side shunts per phase.

## Open items

- [ ] Check the wiring against `hardware.md`: IN2/IN3 or CS2/CS3 are crossed (built with `AG_SENSE_SWAP_VW`).
- [ ] Origin of the single-sample common-mode glitch on the CS inputs (scope on a CS pin; try the ADC without
      sample-and-hold).
- [ ] Winding resistance with a multimeter, to split the 3.9 ohm seen by `ident` into motor and driver parts.
- [ ] Back-EMF is too small for load-angle sensing below ~14 rad/s at the motor: gearing, or dead-time /
      resistance compensation in the voltage model.
- [ ] A start-up self-test that finds the phase order and sign of the sense channels automatically.
- [ ] Braked-shaft comparison done once at 19 rad/s (agreement within 0.15 rad). Repeat with a calibrated load
      (known torque), at lower speeds, and log faster than 20 Hz (the trace buffer or a burst telemetry mode).
- [ ] The load-angle estimate is not valid below about 14 rad/s at the motor: gearing or better compensation.
- [ ] **Standstill tracking does not work on the 2804 + DRV8316** (flux odometer fooled, field slips poles
      during loading, compliance figure meaningless). Decide: better standstill voltage model, another
      principle, or a plain hold after contact. Until then do not trust `object=` / `compliance=`.
- [ ] **[bench]** Re-run the grip cycle to confirm HOLD settles after the one-probe fix.
- [ ] The software-I2C AS5600 driver has never met a real device; the Z index is unused.
- [ ] Current resolution with 0.15 V/A is 5.4 mA/count: decide on oversampling once real noise is seen.
- [ ] L298N stepper path: per-leg shunts on the two sense pins of each chip (4 signals, only 3 PGA inputs) or one
      shunt per bridge read unsigned; saturation-drop compensation in the voltage model; `config.c` stepper
      default topology; the HAL's fixed trough sampling.
- [ ] **[bench]** Stack high-water mark with the motor running; fault trap with outputs enabled.
- [ ] `t_ms` wraps after 71.6 min (derive it from the 1 kHz tick instead of the microsecond clock).
- [ ] **[bench]** LED1 heartbeat by eye. UART on D0/D1 is untested and no longer needed for bring-up.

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
