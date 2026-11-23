# Winding temperature rise during a long hold, 2026-11-22

Bare 2804 motor in free air on the SimpleFOCMini v2, 12 V, rotor at standstill, measured with
`python tools/thermal_hold.py build/ra6t3_sfmini --current 0.5 --minutes 9`. Room temperature was not measured.

## Method

At standstill the voltage vector the controller applies is R x I plus a fixed error. Its amplitude is read from
the current-loop black box (commanded high times and bus voltage, median of 256 samples). At constant current a
rise of that voltage is a rise of the winding resistance, and copper gains 0.393 % per kelvin.

## Resistance (taken afterwards, motor still slightly warm)

| Current | 0.20 A | 0.30 A | 0.40 A | 0.50 A | 0.40 A | 0.30 A | 0.20 A |
|---|---|---|---|---|---|---|---|
| Voltage | 0.823 V | 1.211 V | 1.601 V | 2.008 V | 1.605 V | 1.214 V | 0.826 V |

Straight line through all seven: V = 0.036 V + 3.93 ohm x I. The fixed error is small, so the 3.9 ohm the
controller sees is real resistance (winding plus about 0.1 ohm of driver), not an artefact of dead time. It does
not match the maker's table (5.1 ohm "winding", 2.3 ohm "phase"). `ident` reads about 0.15 ohm high (4.10 cold)
because it divides voltage by its 0.25 A test current, fixed error included.

## The hold: `hold-0.5A.csv`

Thirteen readings at 0.5 A from 42 s to 549 s: 1.9495 V rising to 2.0335 V. An exponential fits them within
2 mV: V(t) = 2.067 - 0.128 x exp(-t / 390 s), so 1.939 V at the start.

| | Resistance rise | Winding temperature rise (3.85 ohm of copper) |
|---|---|---|
| After 9 minutes, from the voltage | +0.19 ohm | +13 K |
| After 9 minutes, by `ident` 17 s after the hold | +0.28 ohm | +18 K |
| Steady state, extrapolated from the fit | +0.26 ohm | +17 K (up to about +25 K on the `ident` figure) |

Time constant about 6.5 minutes (5 to 8 fit almost equally well). Heat at 0.5 A: 1.5 x I^2 x R = 1.5 W, so
roughly 12 to 17 K per watt for the bare motor in still air. Scaled with the square of the current, steady
state: 0.4 A about +11 to +16 K, 0.8 A about +45 to +65 K, 1.0 A about +70 to +100 K.

`ident` during cool-down: 4.38 ohm at 17 s, 4.26 at 137 s, 4.25 at 326 s, 4.18 at about 11 minutes (cold 4.10).

## What not to read from the file

The three rows marked `cold` and the row marked `hot` are not valid. With the firmware of that run, changing the
current during a hold started the re-load sequence, so those readings were taken while the gripper was not
simply holding (the "0.5 A" cold row equals the 0.4 A one). That behaviour has since been removed for the
stop-and-hold mode, and the table above was taken after the change. The summary the script printed for that run
(+0.87 ohm, +116 K) came from the invalid cold row and is wrong.

## Limits of this measurement

One run. Average winding temperature, not the hottest spot. Bare motor in free air: inside a printed mount it
will run warmer. The voltage and `ident` figures differ by 0.09 ohm, which is the uncertainty to assume.
