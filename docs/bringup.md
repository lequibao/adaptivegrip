# Bring-up procedure

Follow the order of the brief (section 29): sensing before drive, drive before torque, torque before the mechanism.
Every step lists what to check and which firmware command or constant it touches. Record results in
[engineering-log.md](engineering-log.md).

## 0. Bench

- Lab supply with current limit, first 12 V / 0.5 A limit, motor **disconnected**.
- FPB-RA6T3 on USB (J8), J-Link software ≥ 8.4. The console runs through the debugger (`tools/rtt_console.py`);
  a 3.3 V USB-UART adapter on D0/D1/GND is optional.
- The firmware prints a CSV telemetry header at boot and answers commands with `ok`/`err`.
- Python 3.13 for `tools/plot_telemetry.py` (optional).

## 1. Firmware build and flash (Phase 1)

```bash
python tools/fetch_fsp.py
```
```bash
cmake -S firmware/port/ra6t3 -B build/ra6t3 -G Ninja -DCMAKE_BUILD_TYPE=Debug -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake -DARM_TOOLCHAIN_DIR="<arm-none-eabi bin>"
```
```bash
cmake --build build/ra6t3
```
```bash
python tools/flash.py build/ra6t3
```

`flash.py` takes the build directory (or a `.hex`) and always selects the board's on-board J-Link OB by serial
(1088415565 on this bench; `--serial` to change). Never run J-Link Commander without `-USB <serial>` when another
J-Link is plugged in: it takes whichever probe it finds and resets that target. The raw equivalent is
`JLink.exe -USB 1088415565 -device R7FA6T3BB -if SWD -speed 4000 -autoconnect 1 -CommandFile tools/flash.jlink`
(stepper build only).

Console through the debugger (no USB-UART adapter, no COM port):

```bash
python tools/rtt_console.py
```
```bash
python tools/rtt_console.py -c "telemetry off" -c status -c faults
```

The first form is interactive; the second sends commands and prints the replies. `--log run.csv` keeps the
telemetry. The script attaches to the running target without resetting it and always selects the probe by serial.
The same console is still on SCI0 (D0/D1, 115200 8N1) if an adapter is ever wired.

Check: LED1 blinks slowly (600 ms), `status` answers with `state=DISABLED`, telemetry lines arrive at 20 Hz,
`t_ms` advances 50 per line (AGT tick and DWT clock are right), `faults=0x0`.

LED2 blinking fast (8 Hz) means a HardFault was trapped: the outputs are off and `g_fault_record` holds the fault
registers (read it over SWD at the address `arm-none-eabi-nm` gives). Reset to recover.

The two LEDs in normal operation:

| LED | Shows | Meaning |
|---|---|---|
| LED1 | slow blink (600 ms) | stage disabled |
| LED1 | fast blink (150 ms) | enabled, open or opening |
| LED1 | steady | closing, or holding |
| LED2 | steady | holding an object judged **rigid** |
| LED2 | blinking (2.5 Hz) | holding an object judged **soft** |
| LED2 | dark | nothing held, closed on nothing, or held without a clear verdict (medium, unknown) |
| LED2 | fast flicker (10 Hz) | a fault is set (`faults`), whatever the state |

If the first flash misbehaves, confirm the clock tree: with `telemetry off`, `status` every second must show
`t_ms` advancing 1000 ± 10 (ICLK 200 MHz, PCLKB 50 MHz).

## 1b. SimpleFOCMini v2 + 2804 motor: first steps

For this set-up (wiring and background in [hardware.md](hardware.md), set-up A) sections 2 and 3 below change as
follows. Build with `-DAG_BOARD_SIMPLEFOC_MINI_V2=ON` (plus `-DAG_SENSE_SWAP_VW=ON` while phases 2 and 3 are
crossed in the wiring), flash with `python tools/flash.py build/ra6t3_sfmini`. Steps 1-5 passed on 2026-11-22
(engineering log). After any trip, `python tools/trace_dump.py build/ra6t3_sfmini` shows the last 12.8 ms of raw
current samples before the stage went off.

1. Wire signals and grounds with the driver supply **off**. `status` must show `motor=bldc`, `faults=0x0`.
2. Supply on, 12 V, limit 0.5 A, motor **not** connected. `status` must show `vbus` within about 0.5 V of the
   supply (checks the `VCC/11` pin and A3). If it is far off, fix that before going on.
3. `enable`. Expected: LED1 fast, `faults=0x0`, `ia/ib/ic` within about +/-0.03 A. A fault `offset_cal` means a
   CS output is more than 100 mV from 1.65 V with the driver awake: measure CS1-CS3 with a meter and report the
   values. `disable`.
4. Supply off, connect the motor, supply on (limit 0.5 A). `enable`. If `faults` shows the software over-current
   immediately, the current-sense sign is reversed: rebuild with `-DAG_CSA_POLARITY=1.0f`.
5. `ident`. It ramps a voltage on phase 1 until 0.3 A flows, holds 200 ms and releases; the rotor snaps to one
   position. `params` then shows the measured `motor_r` / `motor_l` (expected near 2.3 ohm, 0.9 mH). A message
   "sense polarity reversed" has the same remedy as step 4.
6. Continue with section 3 step 3 (`home`, free finger), keeping in mind there is no mechanism yet: the rotor
   simply turns.

The supply current limit is the hardware safety net during these steps; keep it at 0.5 A until step 5 has passed.

## 1c. Reference encoder, optional

Wiring and background in [hardware.md](hardware.md). The encoder only feeds the telemetry and the `enc` command.
The bench motor has an incremental A/B encoder (build option `AG_ENCODER_QUAD_CPR`, on in the preset).

1. `enc scan` (stage disabled) shows the raw count and the A/B levels; turning the rotor by hand must change the
   count, about 4096 per turn. `enc` shows the same as angle: `enc_rad`, one turn = 6.283.
2. `enable`, wait a second with nothing touching the shaft, then `enc zero`. From here `delta_true` in the
   telemetry is the true load angle (field minus rotor, electrical radians) to compare with `load_angle`, and
   `enc_ok` is 2. For a tighter zero raise the hold first (`set idle_i 0.3`): at the default 0.1 A friction can
   park the rotor a few tenths of a radian off the field axis.
3. Any move: `enc_vel` equals `vel_rad_s` in magnitude; the counting direction is found during the first
   electrical turn (`enc` shows `dir=+1` or `dir=-1`; the first few `delta_true` values of that move are not yet
   meaningful). `delta_true` stays within a fraction of a radian while the rotor follows, grows when the shaft is
   braked, and runs past +/-pi if the rotor slips poles.

With an I2C AS5600 instead (`AG_ENCODER_AS5600`): `enc` must report `present=1 magnet=ok`; if it does not,
`enc scan` reports the idle level of both lines, whether the MCU can pull them low, their rise time, every
address that acknowledges with the wires as intended and swapped, and finally searches the other free header pins
for the sensor. Lines that change level when the rotor moves are not an I2C bus but A/B outputs: use the
quadrature option.

The firmware zeroes the encoder by itself each time the stage is enabled; `enc zero` is only needed to do it
again by hand.

Reference figures from 2026-11-22 (0.25 A): at 6.3 rad/s the load-angle estimate is not valid. At 19 rad/s,
free rotor: true load angle -0.13 rad, estimate -0.19 rad; rotor braked by hand: true -0.69 rad, estimate
-0.70 rad, and the homing move stops by itself 0.4 s after the braking starts.

## 1d. Grip cycle on the bench motor (demo mode)

The 2804 profile stops on contact, holds, and judges the object from the load rise during the approach
(engineering log, 2026-11-22). Without a mechanism, a virtual reduction makes the closing move long enough:

1. `enable`, `ident`, `set ratio 150` (1.2 rad of finger = 180 rad at the motor, about 9 s at 20 rad/s).
   A build configured with `-DAG_MECH_RATIO=150` has the ratio from power-up, so the button alone is enough
   (the bench build directory is configured that way). Without `ident` the profile's R and L are used; they
   count as measured, so the hold currents by class apply from a cold start.
2. `close` with nothing in the way: APPROACH, then HOLD with "closed: no object detected". `release` returns.
3. `close` and grab the rotor after a couple of seconds: APPROACH, CONTACT, HOLD. `status` shows `object=` and
   `compliance=` (motor rad per amp; small = stiff). `release` to open.
4. `set approach_i <A>` changes how hard it presses before stopping; `set_current <A>` sets the hold current
   (during a hold it changes the current and nothing else). Measured in free air: nine minutes at 0.5 A warm
   the winding by 13 to 18 K; keep 0.8 A to seconds.

The user button S1 does the same without a console: one press enables, the next closes, the next releases
(and a press in FAULT clears the fault). With a recording running (`python tools/rtt_console.py --log run.csv`)
every state change adds a line starting with `#`, and the CONTACT line carries the stiffness measurement.

After a grab, `python tools/contact_dump.py build/ra6t3_sfmini --rows` shows the 100 ms around the stop at
2.5 kHz: rotor speed from the encoder, the estimate and the true load angle, the reflex counter. The board
keeps the first four contacts after `ctrace clear`, each with the firmware's own reading (field travel,
compliance, class), so a grab made without a recording is not lost; `--csv prefix` also writes
`prefix_readings.csv`. Reference traces: `docs/data/2026-11-22-hand-grabs/`.

Parameters set on the console are not stored; a reset restores the compiled ones.

For an audience: `python tools/live_display.py`, then open http://127.0.0.1:8765 (add `--log file` to keep
the stream, `--replay file` to play a recording back). It holds the debug probe, so close `rtt_console.py`
first; operate the board with S1.

For confidence before a demonstration: `python tools/soak_test.py --until-ms 0 --min-cycles 20 --log
build/soak.txt` runs close/release cycles in free air and checks each one (2026-11-22: 126 of 126 good).

Other tools for this set-up: `python tools/stack_mark.py build/ra6t3_sfmini` (deepest use of the main stack
since reset: 1752 of 4096 bytes after a close and release, 2026-11-22), `python tools/trace_dump.py
build/ra6t3_sfmini` (last 12.8 ms of the current loop; it now keeps running through sense glitches, see its help
for catching one), `python tools/make_grab_figures.py` (results page from contact traces).

### The finger mechanism and its friction map (`AG_MECHANISM=finger30`)

The printed finger (`mechanism/finger/`) does not run at a flat load angle: with nothing in the way the level goes
from about -0.05 to 0.33 rad along the travel and the estimate ripples by about 0.1 rad as the gears turn
(2026-11-25). A fixed stop level and a fixed start of the rise measurement laid over that see the mechanism as
much as the object. With `fmap` on, the firmware learns what the load angle reads along the empty travel and
judges contact and object on the excess over it.

With the `finger30` image, after every enable (the gears do not hold the finger while the stage is off, so each
enable is a new home and a new map):

1. Finger at the open-stop post. Table **empty**.
2. Press S1 (`enable`).
3. Press S1 again (`close`). This first close is the learning pass: it runs to the end of the travel, learns, and
   opens again by itself (`# ... RELEASE mechanism learned: opening`). If it meets something on the way it stops,
   holds nothing, opens again (`learning pass stopped by a contact: nothing learned, opening`), and the next
   close tries again.
4. From then on every close is a normal grip. LED2 steady: rigid. LED2 blinking: soft. Dark: no verdict or no
   object. Closing on nothing ends 34 rad from the post, short of the wall, with `closed: no object detected`.

Set the object flat against the wall: the reading is the travel between first touch and the stop, and an object
that slides or tips before it is pinned adds to it. A sponge needs a few seconds to spring back between grips.

| Console | |
|---|---|
| `fmap` | what the map holds: valid, bins, lowest / mean / highest learned level; `fmap clear` forgets it |
| `learn` | forget the map; the next close learns again (only while open) |
| `set fmap 0\|1`, `set fmap_auto 0\|1` | the map as a whole; learning on the first close without a valid map |
| `set exc_stop <rad>` | stop when the load angle is this far above the learned level (finger: 0.60) |
| `set exc_start <rad>` | the rise measurement starts at this excess (0.15) |
| `set exc_lpf <Hz>` | cutoff of the average that excess is judged on (finger: 50, about 3 ms) |
| `set exc_drop <0.1..1>` | a started measurement is dropped when the average falls this fraction of `exc_start` below the start (finger: 1 = only back on the learned level) |
| `set rigid_thr`, `set soft_thr` | class limits in motor rad per amp (finger: 15 and 16; rigid blocks 5 to 15, soft blocks 17 to 41 on 2026-11-25) |
| `set session_home 0\|1` | for a mechanism that holds its position with the stage off: keep the first enable's position as home across later enables (off for the finger) |
| `jog <rad>` | move home by this much at the motor (positive = closing), only while open |

The absolute stop level (`load_target`) stays in force with the map. A contact line measured on the excess
carries `b0=` and `b1=`, the learned level at the two ends of the rise. The map is dropped when the approach
current, speed or acceleration changes (the next close learns again), after a release that was blocked, on a
`home`, and with every disable unless `session_home` is set.

What the map cannot take out: load that depends on where the *rotor* is and shifts when the rotor lags (cogging),
as opposed to where the field is. It is indexed by the field position.

## 2. Current sensing (Phase 2) — motor disconnected

1. `enable` → the stage stays off while 512 zero-current samples are averaged, then LED1 blinks fast. `status`
   must show `|id| < 0.05 A`, `|ia|,|ib| < 0.05 A`. If `faults` reports `offset_cal`, a channel is more than
   150 mA from mid-rail: check the PGAVSS000 (A4) Kelvin wire and the AN000–AN002 wiring.
2. Inject a known DC current through one shunt (bench supply through a 10 Ω power resistor and the shunt, 0.3 A) and
   compare `ia`/`ib` in telemetry with the supply reading. Expected scaling 233 mV/A at the ADC (gain 2.333 ×
   0.1 Ω). Correct with `set amp_gain <G>` if the PGA gain code differs on hardware; sign per phase is defined in
   `drivers/adc_current.c` (low-side shunts read −I).
3. Record the resistor rating: `set shunt_w <W>` (0.25 for 1206, 1 for 2512 parts). The firmware then limits the
   RMS current to √(W·0.5/0.1).
4. Flip a shunt direction if the sign is wrong rather than editing code; note it in the log.

## 3. Motor identification and basic drive (Phase 3/4)

With the motor connected and the supply limited to 1 A:

1. `enable`, then `ident` → the alpha axis (stepper phase A, then B) is driven with a slow voltage ramp to 0.4 A,
   held 200 ms, and released; R from V/I and L from the current decay are written to the configuration and the
   current-loop gains are re-derived. `status` shows `unknown=` without `motor_R_L` when it succeeded, `params`
   lists `motor_r`, `motor_l`. Typical NEMA17: 1–3 Ω, 2–5 mH.
2. Enter the datasheet values that cannot be measured here and mark them verified:
   `set motor_kt <Nm/A>` (stepper: holding torque ÷ (√2 × rated phase current); BLDC: 60/(2π·Kv) per A of iq),
   `set motor_rated_i <A>`, `set motor_max_i <A>`, pole pairs in `config.c` (stepper: 200 steps/rev → 50;
   BLDC: magnets/2), then `verify_motor`. Until then the current is capped at 0.3 A.
3. `home` (with the finger free): the field rotates toward the open side at 2.5 rad/s with 0.4 A; without a stop the
   homing fails cleanly after 1.2× the configured range. Watch `vel_rad_s` and `bemf_ratio` (≈1 when synchronous).
   This verifies direction and synchronism; swap one winding (stepper) or two phases (BLDC) if the direction is
   wrong, or set `set closing_dir -1`.
4. Check the load-angle estimate: `load_angle` in telemetry should sit near 0.1–0.3 rad while turning freely and
   rise sharply when the shaft is braked by hand; `bemf_ratio` collapses toward 0 when the shaft is held.

## 4. Torque control (Phase 5)

`close` with nothing in the way runs to the finger limit and holds at `grip_i_min`. Change `set_current 0.3`,
`0.6`, `0.9` and feel the holding torque change. The hold torque estimate `grip_torque_est` follows Kt·I·sin δ.

## 5. Mechanism (Phase 6)

Measure and enter: `set ratio <motor rad per finger rad>`, `set finger_len <m>`, `set contact_radius <m>`,
`set finger_max <rad>`, efficiency (`set efficiency`), then `verify_geometry`. `home` finds the open stop; the
back-off angle is `homing_backoff_rad`.

## 6. Contact detection (Phase 7)

`close` against a rigid block at the default approach (3 rad/s, 0.6 A). The telemetry should show the state
sequence APPROACH → CONTACT → GRIP → HOLD within ~0.3 s of the finger touching, `contact` = 1, and the reported
contact angle within one load angle of the true position. Tune with `set load_thr`, `set bemf_thr`, `set conf_thr`,
`set approach_v`, `set approach_i`. If the stepper loses steps at impact, lower the approach speed or raise the
current (the reflex needs ~3 ms; at 3 rad/s a 50-tooth rotor sweeps 0.45 rad electrical in that time).

## 7. Hold and compliance (Phases 8/9)

Grip foam, a plastic bottle and a steel block: `status` reports `object=` and `compliance=` (object-only, rad per A).
Expected ordering soft > medium > rigid; the thresholds `soft_thr` / `rigid_thr` are in rad/A (Kt / k_object).
Friction in the pivot biases results toward "stiffer"; the firmware subtracts the free-running load measured during
the approach. The standstill load-angle tracker is accurate to about ±0.3 rad electrical (seed uncertainty at the
freeze); the odometer steps themselves are accurate to ~0.02 rad.

## 8. Faults

- Short the nFAULT input (D2) to GND while holding: outputs must drop within one PWM period, `faults` shows
  `driver`, `clear_fault` is refused until the pin is released.
- Lower `set max_i` below the hold current: the software trip must kill the stage within one current-loop period.
- Pull the bus below `vbus_min` with a measured divider: `vbus` fault.

## Measuring Kt when the datasheet is missing

Spin the motor by hand or with a drill at a known speed and measure the line-to-line (BLDC) or phase (stepper)
back-EMF amplitude on an oscilloscope: Ke = Vpk / ω_mech. Stepper: Kt [Nm per A of vector current] = Ke ×
rotor teeth ÷ … see the derivation comment in `Config_Derive()`; the simple form is Kt = N_r·λ with
λ = Vpk / (N_r·ω_mech). BLDC: Kt = 1.5·p·λ with λ = Vpk,phase / (p·ω_mech).
