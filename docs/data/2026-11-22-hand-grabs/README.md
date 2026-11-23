# Hand grabs on the bare rotor, 2026-11-22

Four contact traces read from the board with `python tools/contact_dump.py build/ra6t3_sfmini --csv ...` after the
user grabbed the spinning rotor by hand: two firm grabs, then two soft ones (through a cloth or sponge, tightened
until the rotor stopped). Set-up: FPB-RA6T3, SimpleFOCMini v2 (DRV8316), 2804 gimbal motor with its quadrature
encoder, 12 V, approach at 20 rad/s with 0.3 A, virtual reduction `set ratio 150`, demo mode (stop on contact,
hold, object judged from the load rise during the approach).

Each file holds 256 samples at 0.4 ms, ending 9 ms after the contact latch (t = 0):

| Column | Meaning |
|---|---|
| `t_ms` | time relative to the latch |
| `rotor_speed` | rotor speed from the encoder, rad/s, positive in the direction of travel |
| `field_speed` | speed of the applied field, rad/s (mechanical) |
| `est_delta` | the firmware's fast load-angle estimate, rad electrical, positive = rotor lagging |
| `true_delta_rel` | load angle from field and encoder, relative to the start of the window |
| `ratio` | fast back-EMF ratio (1 = synchronous) |
| `reflex` | debounce counter of the contact reflex (latches at 120) |
| `flags` | bit0 estimate valid, bit1 ratio valid, bit2 load-angle hit, bit3 stall hit, bit4 after latch, bit5 rise active |
| `rotor_rad`, `field_rad` | positions accumulated over the window, rad at the motor |

What the firmware reported for the same four contacts (the `#` event lines of the console):

| File | Label | Field travel during the load rise | Object compliance | Class |
|---|---|---|---|---|
| `1-firm.csv` | firm | 0.0165 rad | 0 rad/A | rigid |
| `2-firm.csv` | firm | 0.3038 rad | 1.83 rad/A | rigid |
| `3-soft.csv` | soft | 7.2714 rad | 61.0 rad/A | soft |
| `4-soft.csv` | soft | 3.2424 rad | 23.5 rad/A | soft |

The load rise of the soft grabs lasted 364 ms and 162 ms, longer than the 93 ms the trace keeps before the latch,
so those two files show only its end (the estimate is already at +0.6 rad when the window opens).
