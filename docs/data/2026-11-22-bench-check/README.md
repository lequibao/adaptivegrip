# Bench check with the live display, 2026-11-22

Hand grabs on the bare rotor by the user, operated with the S1 button, the live display running. Same set-up and
trace format as `../2026-11-22-hand-grabs/` (see its README). Each folder holds the four contact traces
(`g_N.csv`), the firmware's reading stored with each trace (`readings.csv`) and the state-change lines of the
console (`events.txt`).

## `before/`: firmware of commit ebdc376 plus the position-counter fix

| Grab | What the hand did | Latched by | Rotor stopped in | Firmware reading | True load angle at the stop |
|---|---|---|---|---|---|
| 1 | firm | stall path | 9 ms | rigid, 2.04 rad/A | 0.93 rad |
| 2 | soft, through a cloth | load-angle path | (still turning) | soft, 57.6 rad/A | 0.35 rad (relative) |
| 3 | as abrupt as possible | stall path | 16 ms | no reading, class unknown | 1.04 rad |
| 4 | firm, then held during the return | stall path | 29 ms | rigid, 2.17 rad/A | 2.31 rad |

After grab 4 the return move was blocked by hand: RELEASE at 791 892 ms, "open (blocked while opening: stopped,
home required)" 0.73 s later. First time a blocked return was seen being stopped on hardware.

What the traces show:
- No field step at any latch (0.008 rad per sample, ordinary motion).
- Grabs 1 and 3 are the same event: the rotor is stopped within 10 to 16 ms, the estimate goes unusable 7 to
  8 ms before the latch at about 0.2 rad, and the stall path latches. Grab 1 was called rigid only because a
  single ripple sample (0.37 rad, 18 ms before the latch) had started a rise measurement; grab 3 had no such
  sample and came out as unknown.
- Grab 4: the estimate flickered between usable and not while the back-EMF ratio sat between 0.35 and 0.52,
  neither stop condition held, the debounce counter went up and down for about 20 ms, and the field ran on
  until the true load angle was 2.3 rad, past the torque peak.

## `after/`: with the two changes made in response

Changes: (1) a latch on the stall path with no rise, with the estimate usable until at most 30 ms before, is
classed rigid without a figure (`abrupt=1` on the console line); (2) while the estimate is unusable the debounce
counter is held instead of decayed, for at most 10 ms in a row.

| Grab | What the hand did | Latched by | Rotor stopped in | Firmware reading | True load angle at the stop |
|---|---|---|---|---|---|
| 1 | as abrupt as possible | stall path | 5 ms | rigid, no figure (abrupt) | 1.29 rad |
| 2 | as abrupt as possible | stall path | 8 ms | rigid, no figure (abrupt) | 0.84 rad |
| 3 | firm | stall path | 43 ms | rigid, 0.0 rad/A | 1.51 rad |
| 4 | soft, through a cloth | load-angle path | (still turning) | soft, 30.9 rad/A | 0.41 rad (relative) |

All four as intended. The largest true load angle at a stop is 1.5 rad against 2.3 before, but these are
different grabs by hand, three after against one before: it does not prove the second change, it only shows
nothing got worse. Eight free-air cycles before these grabs gave no false contact.

Not covered by a simulation test: the host plant model keeps a usable estimate even against a very stiff
object, so the abrupt path has only been seen on hardware (twice).
