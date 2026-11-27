# Single-finger mechanism for the 2804 motor

The project's mechanism: the motor turns a finger through two stages of spur gears (30:1) and the finger closes
against a fixed wall above a small table. Only rotating joints, all back-drivable, so nothing can lock, and the
friction the motor sees is a small fraction of its torque. (A printed screw vise was tried first and dropped:
its screw took 6 to 7 mNm to turn and locked under load.)

Designed 2026-11-24, printed and assembled 2026-11-25, and running with its own firmware image since the same
day: the finger closes with negative motor rotation, the gears take 1 to 3 mNm to turn of the 11 mNm
available, and a solid block and a sponge are told apart on LED2. The model is `build.py` (FreeCAD script, every dimension is a
named number at the top); the printable files are in `out/`.

    "C:\Program Files\FreeCAD 1.1\bin\freecadcmd.exe" mechanism/finger/build.py

![Isometric view of the assembly: table and wall on the left, finger and its pivot, the two gear stages, the motor on the right](out/view_iso.svg)

The assembly as the script draws it (`out/view_iso.svg`; `out/view_top.svg` is the view from above). From left
to right: the table with the fixed wall behind it, the finger with its pad, the open-stop post in front of the
finger's pivot, the compound gear on its axle, and the motor with its pinion.

The script also checks that no two parts overlap at eight finger positions with the teeth in mesh (0 mm3), with a
control case that must fail (gear half a tooth out of step: 20 mm3).

## What it assumes about the motor

| | Value used | From |
|---|---|---|
| Stator face (down) | 4 x M2.5 on a 13.4 mm square (19 mm circle) | maker's drawing |
| Rotor face (up) | 4 x M2.5 on a 16 mm circle, 3 mm of thread, 12 mm hub 2.5 mm high | maker's drawing |
| Rotor face above the mounting surface | 30 mm | measured by the user: motor, 6 mm spacers, encoder board, 6 mm spacers |
| Motor diameter | 34.5 mm | maker's drawing |

The motor stands on the base on its own spacer stack with the encoder board underneath, exactly as it is now;
the base only has four holes for it. If the 30 mm is off by a millimetre either way the gears still mesh: the
motor pinion's teeth are 10 mm long for a 7 mm wheel.

## Print first: `fit_test.stl` (about ten minutes)

It has the four stator holes, the opening for the rotor hub with marks for the rotor holes, a 6 mm axle stub and
a ring with the running bore. Check: the plate drops onto the motor's bottom spacers, the ring turns freely on
the stub without rattling. If the ring is tight, raise `BORE` in `build.py` (6.35) and rebuild.

## Parts

| File | Count | Print orientation | Notes |
|---|---|---|---|
| `base.stl` | 1 | plate down | 169 x 87 x 84 mm; 15 % infill is enough; no supports |
| `motor_pinion.stl` | 1 | flange down | 12 teeth; 100 % infill |
| `compound_gear.stl` | 1 | large gear down | 60 and 12 teeth; 4 perimeters |
| `finger.stl` | 1 | flat, pad pointing up | 72-tooth sector, arm and pad |
| `retainer.stl` | 2 | flat | washers that keep the gear and the finger on their axles |

0.4 mm nozzle, 0.2 mm layers, PLA or PETG. The teeth are module 1; if the first layer squashes outwards
("elephant's foot") trim it or the gears will bind.

## Other hardware

- 4 x M2.5 x 8 for the pinion on the rotor. Not longer: the rotor allows 3 mm of thread and these go in 2.8 mm.
- 4 x M2.5 from below through the base into the bottom spacers (M2.5 x 6 if the spacers have a threaded hole;
  if they end in a stud, a nut fits in the recess under the base).
- 2 x M3 x 10 or 12, which cut their own thread into the tops of the two axles.
- A drop of light oil or PTFE on the two axles. A strip of foam or rubber on the two pads if you like.

## Assembly

1. Screw the motor, on its spacer stack, to the base from below.
2. Put the pinion on the rotor, hub in its recess, and fit the four screws. The tooth gaps line up with the
   screws so a driver reaches them.
3. Slide the compound gear down its axle (the one nearest the motor); the teeth slide into the pinion's.
4. Slide the finger down the other axle, with the arm between the open-stop post and the wall.
5. A retainer and an M3 screw on each axle. Tighten until the screw seats, then check that gear and finger
   still turn freely: the axles are 0.5 mm longer than the parts on them.
6. Turn the finger by hand over its whole swing. It must move easily and drive the motor round; any tight place
   has to be found now.

## Numbers

- Ratio 30:1 (12:60, then 12:72). Finger travel 69 degrees = 1.2 rad, which is 36 rad at the motor: 1.8 s at
  20 rad/s.
- Pad centre 48 mm from the pivot. Opening between pad and wall about 54 mm at the open stop.
- Force at the pad, estimated with 80 % gear efficiency: about 5.5 N at 0.3 A, 9 N at 0.5 A.
- Centre distances 36.1 and 42.1 mm (0.1 mm of play added to each).

## Firmware for it

The build option `-DAG_MECHANISM=finger30` sets the ratio (30), the pad radius (48 mm), the swing (69 degrees),
an assumed gear efficiency of 80 %, an approach acceleration of 100 rad/s2 (at speed after 4 degrees of
finger travel) and the closing direction (negative motor rotation, as found on the assembled mechanism). The
approach is the bare-rotor one, 0.3 A and 20 rad/s, with no separate release current. Found on the mechanism
(2026-11-25) and also in the preset:

- The travel ends 34 rad from the open-stop post, about 1.5 rad short of the wall, so closing on nothing always
  ends with `closed: no object detected`. Nothing thinner than 3 mm is gripped.
- The friction map is on. The first close after every enable is a learning pass with the table empty; contact
  and object are then judged on the load angle above the learned level (stop 0.6 rad above it, measurement from
  0.15 rad above it on a 3 ms average). Procedure and console settings: `docs/bringup.md`, section 1d.
- Class limits 15 and 16 rad/A: a rigid block reads 12 to 14 as a rule (the printed mechanism gives about 2 mm
  at the pad by itself), at most 14.7 so far; a soft block reads 17 to 41. LED2 steady = rigid, blinking = soft,
  dark = no verdict (15 to 16).

The image is built in `build/ra6t3_finger`:

    cmake -S firmware/port/ra6t3 -B build/ra6t3_finger -G Ninja -DCMAKE_BUILD_TYPE=Debug ^
        -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake -DARM_TOOLCHAIN_DIR="<arm-none-eabi bin dir>" ^
        -DAG_BOARD_SIMPLEFOC_MINI_V2=ON -DAG_SENSE_SWAP_VW=ON -DAG_MECHANISM=finger30
    cmake --build build/ra6t3_finger
    python tools/flash.py build/ra6t3_finger

If `close` opens the finger all the same (motor phases wired in another order), try `set closing_dir 1` on the
console and then make it permanent with `-DAG_MECH_CLOSING_DIR=1`. Other objects than a block and a sponge may
need other class limits (`rigid_thr`, `soft_thr`).

## Running it

1. **By hand, power off.** Swing the finger from the open stop to the wall. It must move easily and turn the
   motor. Do not go on until it does. Leave it at the open-stop post.
2. **Flash** `build/ra6t3_finger`. Table empty. Press S1 once (enable): the finger stays where it is, and that
   place is home.
3. **Learning pass.** Press S1 again: the finger closes to the end of its travel and opens again by itself.
4. **Empty close.** S1 with nothing on the table: it stops short of the wall with `closed: no object detected`,
   S1 again opens.
   From here on the finger moves 3 s after each press that closes or opens it, so there is time to take the
   hand away. LED1 flickers during the wait, and a second press in that time cancels it.
5. **Objects.** Set the object flat against the wall and press S1. LED2 steady = rigid, blinking = soft; the
   live display (`python tools/live_display.py --rigid-limit 15 --soft-limit 16`) shows the reading.
   `python tools/contact_dump.py build/ra6t3_finger` reads back the 100 ms around the first four stops.

If the mechanism is new or was reassembled, check its friction first, finger near the middle of its swing:
`python tools/friction_probe.py --currents 0.1,0.15,0.2 --speed 4 --seconds 1.5`. Each run moves the finger
about 11 degrees and back; the shaft should follow at 0.15 A or less.

## Not known yet

- A soak of many cycles has not been run on the mechanism.
- Whether the two 16 mm pillars are stiff enough at higher currents (they carry the gear forces as cantilevers;
  estimated deflection 0.1 mm at 1 A).
- Objects other than a solid block and a sponge.
