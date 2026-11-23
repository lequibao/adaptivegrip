# Two hand grabs after the field-step fix, 2026-11-22

Same set-up and file format as `../2026-11-22-hand-grabs/` (see its README), recorded with the firmware that takes
the damping offset into the position reference when the field stops instead of dropping it. One firm grab, then
one soft grab through a cloth.

What changed at the latch (t = 0), from `field_rad`:

| Trace | Field movement in the sample at the latch | Largest field movement in any sample | True load angle, 0.4 ms before and at the latch |
|---|---|---|---|
| `../2026-11-22-hand-grabs/1-firm.csv` (before) | 0.042 rad (0.29 rad electrical) | 0.042 rad, at the latch | 1.23 to 1.49 rad |
| `../2026-11-22-hand-grabs/3-soft.csv` (before) | 0.047 rad (0.33 rad electrical) | 0.047 rad, at the latch | 0.62 to 0.91 rad (relative) |
| `1-firm.csv` (after) | 0.001 rad | 0.009 rad, 12 ms before the latch | 1.05 to 0.99 rad |
| `2-soft.csv` (after) | 0.008 rad | 0.009 rad, 11 ms before the latch | 0.004 to 0.007 rad (relative) |

At 20 rad/s the field advances 0.008 rad per 0.4 ms sample, so the "after" rows show ordinary motion and nothing
else. After the latch the field does not move at all in either set.

Firmware readings: the soft grab was reported as 41.4 rad/A, class soft (`status` after the grab). The reading of
the firm grab was not kept: no console recording was running and `status` holds only the last contact. Rebuilt
from the trace with the firmware's rule (last upward crossing of 0.4 rad to the first sign of the stop
condition) it comes to about 1 rad/A, inside the rigid range below 3; the same reconstruction gives 0 and 0.7
for the two earlier firm grabs, which the firmware reported as 0 and 1.8.
