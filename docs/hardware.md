# Hardware

Status legend: **[DOC]** from Renesas documents / FSP packs, **[DESIGN]** choice made in this project, **[VERIFY]** must be confirmed on the bench before relying on it.

## Board

| Item | Value | Source |
|---|---|---|
| Board | Renesas FPB-RA6T3, RTK7FPA6T3S00001BE | [DOC] |
| MCU | R7FA6T3BB3CFM, LQFP64, Cortex-M33 200 MHz, FPU, TFU, 256 KB flash, 40 KB SRAM, 4 KB data flash | [DOC] FSP pack `Renesas.RA_mcu_ra6t3`, quickstart configuration |
| Debugger | J-Link OB (RA4M2 debug MCU) on J8 micro-B; **no virtual COM port** | [DOC] FPB-RA6T3 user's manual (see research notes) |
| J-Link device name | `R7FA6T3BB` | [DOC] |
| Timers | GPT16E x6 (ch0-5), 16-bit, all with dead time and A/D start request; POEG x4 | [DOC] `bsp_feature.h` |
| ADC | one 12-bit unit, 3 sample-and-hold circuits on AN000-AN002 (the on-chip PGAs on the same inputs are not used) | [DOC] |
| Clocks | HOCO 20 MHz -> PLL 200 MHz -> ICLK 200, PCLKA/PCLKD 100, PCLKB/PCLKC/FCLK 50 MHz | [DOC] quickstart `ra_cfg.txt` |

## Power stage

The board port drives one kind of power stage: a three-phase driver with one PWM input per phase and its own
current-sense amplifiers (the DRV8316 on a SimpleFOCMini v2, below).

Until 2026-11-25 the firmware could also be built for a bipolar stepper on two H-bridges, for 100 mOhm shunts
read through the RA6T3's own amplifiers (PGA), and for a driver with six PWM inputs, and it had a second console
on a UART (SCI0, Arduino D0/D1). None of those ever ran on hardware and they were removed; the engineering log
has the entry.

## Bench set-up: SimpleFOCMini v2 (DRV8316) + 2804 gimbal motor

Sources: SimpleFOC documentation for the Mini v2.3 and its connection page, TI DRV8316 datasheet SLVSF16
(3x PWM truth table, current-sense section), DFRobot FIT1034 motor page. Items the sources do not state are
marked **[VERIFY]**; check the silkscreen of the actual board before wiring.

**Board [DOC].** DRV8316 in 3x PWM mode, hardware-configured (no SPI). Header row 1: `GND GND EN IN3 IN2 IN1`.
Header row 2: `3.3V CS3 CS2 CS1 VCC/11`. Motor terminals M1/M2/M3, supply terminals + and - (5-35 V in the board
table, 8 V minimum on the connection page), 8 A peak. `3.3V` is an **output** of the driver's regulator (20 mA):
never connect it to the FPB's 3.3 V. Current sense: one low-side amplifier per phase, 150 mV/A, output at half
the driver's reference with zero current (reference source not documented; expected 3.3 V, i.e. 1.65 V) **[VERIFY]**.
`VCC/11` is the supply voltage divided by 11. `EN` is "driver enable", active high; which DRV8316 pin it drives
is not documented **[VERIFY]**. No fault output on the header.

**Wiring.**

    SimpleFOCMini v2     FPB-RA6T3
    ----------------------------------------------------
    IN1                  P409  Arduino D5   (U PWM)
    IN2                  P113  Arduino D6   (V PWM)
    IN3                  P205  Pmod2-7      (W PWM)
    EN                   P500  Arduino D4
    CS1                  P000  Arduino A0
    CS2                  P001  Arduino A1
    CS3                  P002  Arduino A2
    VCC/11               P004  Arduino A3
    GND, GND             GND
    3.3V                 not connected
    M1 / M2 / M3         motor phases (any order; direction is fixed later with `set closing_dir`)
    + / -                bench supply 12 V, current limit 0.5 A for the first power-up

Leave D3, Pmod2-4 and D10 (the timers' low-side outputs, not configured as pins), A4 and D2 (fault input,
pulled up internally) unconnected.

**Build.** `cmake ... -DAG_BOARD_SIMPLEFOC_MINI_V2=ON` selects: 0.15 V/A current scaling, bus voltage from
`VCC/11`, the quadrature reference encoder and the 2804 motor profile. Three PWM outputs, one per phase, and the
zero-current calibration with the driver awake are fixed in the port. Add `-DAG_MECHANISM=finger30` for the
finger. Flash with `python tools/flash.py <build dir>`.

**Measured on the bench, 2026-11-22.** EN low = driver asleep (CS pins near 0 V), awake again within 5 ms. CS
zero 1.658 V on all three. CS sign: output rises for current flowing out of the driver into the motor
(`AG_CSA_POLARITY` = +1, now the default). `VCC/11` reads 12.1 V awake. **The wiring as built has phases 2 and 3
crossed between PWM and sense** (the D6 output appears on A2, the Pmod2-7 output on A1): the bench build adds
`-DAG_SENSE_SWAP_VW=ON`. Compare IN2/IN3 and CS2/CS3 with the table above; once the wiring matches it, drop that
option. `ident`: 3.9-4.0 ohm, 1.05-1.08 mH.

**What is different with this driver.**

- The amplifiers measure the low-side FETs, so a sample is only valid while that FET conducts: the existing
  sampling just after the carrier trough is the right instant, and the highest-duty phase is rebuilt from the
  other two when its low-side window gets short.
- The zero is taken at `enable` with the driver awake and all three phases at 50 % duty, after 20 ms of settling.
  With the driver disabled the CS pins carry no meaningful signal: `ia/ib/ic` in the telemetry are garbage in
  DISABLED and that is expected.
- Sign of the CS outputs: measured +1 (see above). With the wrong sign the current loop is positive feedback:
  `enable` trips the software limit within milliseconds, and `ident` stops with "sense polarity reversed".
- About once in tens of thousands of samples all three CS inputs read ~0.2 V low for one sample. The firmware
  removes the common-mode part of the three readings and needs two consecutive over-limit samples to trip.
- Resolution is 5.4 mA per ADC count (0.15 V/A on a 3.3 V, 12-bit converter). At the 0.3 A this motor runs at,
  that is about 55 counts of signal: usable for current control, coarse for the load-angle estimate. Averaging
  or a different gain strap may be needed later.
- No fault line: the DRV8316 protects itself (over-current, thermal) but the firmware cannot see it trip.
- TI's datasheet notes a gain/offset error on phase B when it sinks large currents (see its errata); irrelevant
  below 1 A, to be remembered if the readings of CS2 look odd.

**Motor [DOC, not measured].** 2804 hollow-shaft gimbal motor with AS5600: 12N14P (7 pole pairs), 220 KV,
"phase resistance" 2.3 ohm ("winding" 5.1 ohm), "phase inductance" 0.86 mH ("winding" 2.8 mH), flux 0.0035 Wb,
delta wound, 12 V, rated 0.4 A, maximum 1 A, about 0.03 Nm. Kt per amp of iq = 1.5 x 7 x 0.0035 = 0.0368 Nm/A.
These are in the firmware as the `2804` profile; `ident` measures R and L on the actual motor, and the current
stays capped at 0.3 A until `verify_motor`. The listing may not match the motor in hand exactly.

**Shaft encoder (reference only).** The kit was sold as "with AS5600", but the encoder board on this motor is
labelled `VCC GND SDA SCL Z` and does not answer on I2C at any address. It drives push-pull **A/B quadrature** on
the pins labelled SDA and SCL (seen stepping 00, 01, 11, 10 while the motor turned), 4096 edges per revolution
(1024 lines), and presumably an index pulse on Z. The gripper stays sensorless by design: the encoder is ground
truth for checking the estimates and is never used by the control loops.

The board's silkscreen (photo from the user, 2026-11-22) settles what it is. The 5-pin connector reads
`GND, A/SDA, B/SCL, Z, VCC`; a second 4-pin connector reads `GND, PUSH, OUT, VCC`; there are test pads
`VCC, MODE, B, A, GND`; and two legends give the other pin meanings: `IIC: VCC NC SCL SDA GND` and
`SSI: VCC CSN CLK DO GND`. A note in Chinese says: jumper **open = ABZ mode, shorted = SSI/IIC mode** (an arrow
next to R2 appears to mark the jumper). Those pin names (MODE, PUSH, OUT, CSN/CLK/DO, A/B/Z) are the MT6701's;
the chip itself sits on the other side and was not read. The jumper is open, so the board is in ABZ mode, which
is exactly what was measured. R3/R4 (4.7 k) are most likely the pull-ups that kept both lines high during the
I2C attempts. Shorting the jumper would give an absolute 14-bit angle over I2C or SSI instead; the firmware has
no MT6701 bus driver, and the incremental signals are all the validation needs, so the board is left as it
is.

    Encoder board        FPB-RA6T3
    ----------------------------------------------------
    VCC                  3V3 (Arduino power header)   never 5 V, never the driver's 3.3V pin
    GND                  GND
    SDA  (= A)           P101  Arduino SDA  (J1-9)    GTIOC5A
    SCL  (= B)           P100  Arduino SCL  (J1-10)   GTIOC5B
    Z                    not connected

Firmware: `-DAG_ENCODER_QUAD_CPR=4096` (set by the SimpleFOCMini preset) decodes A/B with GPT5 in phase-counting
mode, all four edges in hardware, polled at 100 Hz. Being incremental it gives no absolute angle and cannot report
its own presence; `enc` always says `present=1` in this build. Resolution 0.0015 rad mechanical = 0.011 rad
electrical with 7 pole pairs. On this bench the count runs opposite to positive field rotation (`dir=-1`), which
the firmware finds by itself.

A software-I2C driver for a real AS5600 was in the port until 2026-11-25. It never met a real device and was
removed.

## Mechanism

The mechanism is the printed single finger in `mechanism/finger/` (30:1 spur gears, this project's own design;
see its README for parts, assembly and numbers).

A printed screw vise was tried before it and dropped on 2026-11-25: its screw took more torque than the motor
may give outside a short free zone (engineering log, 2026-11-24). That vise is a third-party design, the **Tiny
Vise Clamp** by VC Design (<https://printables.com/model/1562871-tiny-vise-clamp>), under a licence that forbids
redistribution: none of its files are in this repository, and none may be added.

## DRV8316 notes

Figures quoted from memory of the TI datasheet are **[VERIFY]** until checked against the datasheet of the exact
board. These notes are generic; the set-up above describes the board actually in use.

**DRV8316.** Integrated 3-phase driver: three half-bridges, gate drive, protection and one current-sense
amplifier per low-side FET. Each amplifier output (SOA/SOB/SOC) sits at half its reference voltage and moves by
gain x phase current; gains 0.15 / 0.3 / 0.6 / 1.2 V/A [VERIFY]. Consequences:

- No shunts of ours. Wire SOA/SOB/SOC to A0/A1/A2; the gain and sign are build options
  (`-DAG_CSA_V_PER_A=<gain>f`, `-DAG_CSA_POLARITY=<+1.0f|-1.0f>`). The amplifier reference must be 3.3 V so the
  outputs stay inside the ADC range.
- The amplifiers measure the low-side FET, so the reading is valid while that FET conducts: the existing trough
  sampling is the right instant.
- The port drives 3x PWM mode only: the three high-side signals are used and the INLx pins become per-phase
  enables [VERIFY]; they must then be driven high (the SimpleFOCMini does that on the board).
- nFAULT (open drain) to D2, nSLEEP / DRVOFF handling to D4 depending on the board [VERIFY].
- The "R" variant is configured over SPI (mode, gain, slew), the "T" variant with pins. An SPI board needs either
  its power-up defaults to suit us or an SPI master added to the port.

## Pin assignment (FPB-RA6T3)

| Function | MCU pin | Header | Notes |
|---|---|---|---|
| Current sense U (CS1) | P000 AN000 | Arduino A0 | sample-and-hold |
| Current sense V (CS2) | P001 AN001 | Arduino A1 | sample-and-hold |
| Current sense W (CS3) | P002 AN002 | Arduino A2 | sample-and-hold |
| Bus voltage divider | P004 AN004 | Arduino A3 | optional, ratio via `-DAG_VBUS_DIVIDER_RATIO` |
| Spare analog | P005 AN005 | Pmod1-8 | |
| PWM U | P409 GTIOC1A | Arduino D5 | GPT1 |
| PWM V | P113 GTIOC2A | Arduino D6 | GPT2 |
| PWM W | P205 GTIOC4A | Pmod2-7 | GPT4 |
| Low-side outputs of the timers | P408, P102, P301 | Arduino D3, Pmod2-4, Arduino D10 | not configured as pins |
| Driver enable (active high) | P500 | Arduino D4 | GPIO out, low at reset |
| Driver nFAULT (active low) | P105 GTETRGA | Arduino D2 | POEG0 hardware output disable |
| LED1 heartbeat / LED2 fault | P207 / P206 | on board | |
| User switch S1 | P304 IRQ9 | on board | reserved |
| Debug DAC0 / DAC1 | P014 / P015 | Pmod2-10 / 9 | debug outputs, unused |
| SWD | P108 SWDIO / P300 SWCLK | J8 | |

Pin function groups: GPT channels 0-3 use the `GPT1` pin function, channel 4 and GTETRG the `GPT0` group (`pin_data.c`). The P105/GTETRGA pin-function selection is **[VERIFY]**.

## Protection chain

1. Software: every ADC frame is checked against `max_phase_current_a`; a trip kills PWM through POEG0 (software disable) and drops the enable pin (`Fault_Raise`).
2. Hardware: the driver's nFAULT pulls GTETRGA low -> POEG0 disables all GTIOC outputs within one PWM edge, independent of software.
3. Bench: current-limited supply (0.5 A at first), motor disconnected for the first power-up.
