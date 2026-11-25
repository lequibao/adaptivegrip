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
| ADC | one 12-bit unit, 3 sample-and-hold circuits on AN000-AN002, 3 PGAs on AN000-AN002 with pseudo-differential mode against PGAVSS000 (P003) | [DOC] |
| Clocks | HOCO 20 MHz -> PLL 200 MHz -> ICLK 200, PCLKA/PCLKD 100, PCLKB/PCLKC/FCLK 50 MHz | [DOC] quickstart `ra_cfg.txt` |

## Power stage options

Either path can be built from the same firmware (`-DAG_MOTOR_BLDC=ON` selects the 3-phase build).

**A. Bipolar stepper (default)** - two H-bridges driven as four independent half-bridge inputs, no hardware dead time (the driver IC provides shoot-through protection). Suitable parts with a usable low-side sense node per half-bridge: DRV8313 (three half-bridges per IC, two ICs), or any discrete half-bridge pair with per-leg shunts. Common-return bridges (L6206, A4950) only see current in the drive state; for those select `AG_SENSE_BRIDGE_RETURN_UNSIGNED` (quarter-period sampling) in `config.c`. [DESIGN]

**B. BLDC / PMSM** - 6-switch inverter with the six gate signals exposed and three low-side shunts (ST X-NUCLEO-IHM08M1 class, Renesas MCI-LV-1 via an adapter, DRV8302/DRV8323 boards). Complementary PWM with 500 ns dead time from the GPT. [DESIGN]

## Bench set-up A: SimpleFOCMini v2 (DRV8316) + 2804 gimbal motor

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

Leave D3, Pmod2-4 and D10 (low-side PWM, unconfigured in this build), A4 (PGAVSS000) and D2 (fault input, pulled
up internally) unconnected.

**Build.** `cmake ... -DAG_BOARD_SIMPLEFOC_MINI_V2=ON` selects: BLDC, three PWM outputs only, PGA bypassed with
0.15 V/A scaling, bus voltage from `VCC/11`, zero-current calibration with the driver awake, and the 2804 motor
profile. Flash with `python tools/flash.py build/ra6t3_sfmini`.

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
no MT6701 bus driver (the I2C driver here is for the AS5600: other address, other registers), and the
incremental signals are all the validation needs, so the board is left as it is.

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

A real I2C AS5600 is supported too (`-DAG_ENCODER_AS5600=ON`, software I2C on the same two pins), but that driver
has never met a real device. Do not use it with this encoder board: it pulls the lines low against the encoder's
push-pull outputs (that happened briefly during the diagnosis, without visible harm).

## Vise (third-party design, reference only)

The vise on the bench is a print of the **Tiny Vise Clamp** by VC Design, published on Printables:
<https://printables.com/model/1562871-tiny-vise-clamp> (model 1562871, published 2026-01-23). The user had one
printed already and reused it. It is not this project's design. The vise is unmodified: the only added part is
a printed adapter of the user's own that couples the motor to the original screw (1:1, no gearing).

Its files are under Printables' "Standard Digital File License": personal, non-commercial use, no sharing or
redistribution of the files or of derivatives, no remixing, no hosting on other platforms or repositories.
Consequences here:

- **None of its files (STL, STEP, slicer projects, or modified versions of them) may be added to this
  repository** or attached to the project page. Refer to the link above.
- Photos and video of the printed vise in the article name the design and its author.
- The firmware preset `AG_MECHANISM=vise1` holds only settings measured on this print (travel, currents,
  limits); it contains nothing of the design.

`mechanism/finger/` is this project's own design and is free of that restriction.

## Other parts on the bench (2026-11-22)

Figures quoted from memory of the TI and ST datasheets are **[VERIFY]** until checked against the datasheet of the
exact board. The DRV8316 notes below are generic; set-up A above describes the board actually in use.

**DRV8316 (BLDC).** Integrated 3-phase driver: three half-bridges, gate drive, protection and one current-sense
amplifier per low-side FET. Each amplifier output (SOA/SOB/SOC) sits at half its reference voltage and moves by
gain x phase current; gains 0.15 / 0.3 / 0.6 / 1.2 V/A [VERIFY]. Consequences:

- No shunts and no PGA. Wire SOA/SOB/SOC to A0/A1/A2 and build with
  `-DAG_MOTOR_BLDC=ON -DAG_SENSE_EXTERNAL_CSA=ON` (`-DAG_CSA_V_PER_A=<gain>f`, `-DAG_CSA_POLARITY=<+1.0f|-1.0f>`).
  A4 (PGAVSS000) stays unconnected. The amplifier reference must be 3.3 V so the outputs stay inside the ADC range.
- The amplifiers measure the low-side FET, so the reading is valid while that FET conducts: the existing trough
  sampling is the right instant.
- 6x PWM mode: UH/UL, VH/VL, WH/WL go to INHA/INLA, INHB/INLB, INHC/INLC and the firmware's complementary
  outputs are used as they are. 3x PWM mode: only the three high-side signals are used and the INLx pins become
  per-phase enables [VERIFY]; they must then be driven high (not by the firmware's low-side PWM).
- nFAULT (open drain) to D2, nSLEEP / DRVOFF handling to D4 depending on the board [VERIFY].
- The "R" variant is configured over SPI (mode, gain, slew), the "T" variant with pins. An SPI board needs either
  its power-up defaults to suit us or an SPI master added to the port.

**L298N x2 (stepper).** Dual full bridge with bipolar transistors, one SENSE pin per bridge (the emitters of both
low-side transistors), no internal freewheel diodes (the module carries eight external ones). Consequences:

- The sense pin is the only place for a ground-referenced shunt. On many modules SENSE A / SENSE B are soldered
  straight to ground; they have to be reachable (jumper or lifted pin) to insert the 100 mOhm resistor between
  SENSE and ground.
- A bipolar low-side transistor cannot conduct backwards, so a shunt on a sense pin only ever sees current in one
  direction (0 to +0.15 V at 1.5 A). With one chip driving both phases the reading is |I| and the sign has to be
  inferred. With two chips, each phase can be built from one half-bridge of bridge A and one of bridge B of the
  same chip (OUT1 and OUT3): each leg then has its own sense pin, the conducting one carries +|I| and the other
  0, and their difference is the signed phase current. That needs four ADC inputs; only three have the PGA.
- Saturation drop is about 2-3 V across the bridge at 1 A [VERIFY] and depends on current. The load-angle and
  back-EMF estimators assume the commanded voltage reaches the winding, so on 12 V this error is as large as the
  signal unless it is modelled. Use the highest supply the motor allows and expect to add a drop compensation.
- Switching is slow; 20 kHz is near the top of what the part does comfortably [VERIFY].
- Inputs are true half-bridge inputs (IN high = output high), enable pins ENA/ENB active high: the stepper build's
  four independent PWM signals fit. There is no fault output; leave D2 pulled up.

Both boards work from the same firmware tree; the DRV8316 path needs no firmware that does not already build,
the L298N path does.

## Current sensing with the 100 mOhm shunts

The RA6T3 PGA pseudo-differential mode takes the shunt voltage directly:

    Vout = G * (ANn - PGAVSS000) + AVCC0/2,  G = 2.333 -> +/-0.4 V input = +/-4 A,  ~3.5 mA per LSB

so no external amplifier is needed [DOC]. Wire each shunt's "hot" end to AN000/AN001/AN002 and the common shunt ground (Kelvin) to P003 (PGAVSS000). The firmware default (`config.c`) is therefore gain 2.333, offset 1.65 V. An 8 mV PGA offset is ~80 mA, which is why the zero-current offset calibration runs at every enable. [VERIFY on hardware: `status` must show about 0 A with the motor disconnected.]

Dissipation: P = I^2 * 0.1 ohm -> 0.1 W at 1 A, 0.4 W at 2 A, 0.9 W at 3 A, 1.6 W at 4 A. The resistor power rating is **UNKNOWN** until read off the part; enter it with `set shunt_w <W>` (50 % derating is applied) and the firmware clips the RMS current limit accordingly. With a 1 W 2512 part the continuous limit is 2.2 A; with 0.25 W 1206 parts 1.1 A. [DOC shunt table in research notes]

## Pin assignment (FPB-RA6T3)

| Function | MCU pin | Header | Notes |
|---|---|---|---|
| Shunt U / stepper A | P000 AN000 | Arduino A0 | PGA0, sample-and-hold |
| Shunt V / stepper B | P001 AN001 | Arduino A1 | PGA1, sample-and-hold |
| Shunt W (BLDC) | P002 AN002 | Arduino A2 | PGA2, sample-and-hold |
| Shunt ground (Kelvin) | P003 PGAVSS000 | Arduino A4 | reference for all three PGAs |
| Bus voltage divider | P004 AN004 | Arduino A3 | optional, ratio via `-DAG_VBUS_DIVIDER_RATIO` |
| Spare analog | P005 AN005 | Pmod1-8 | |
| PWM U high / bridge A input 1 | P409 GTIOC1A | Arduino D5 | GPT1 |
| PWM U low / bridge A input 2 | P408 GTIOC1B | Arduino D3 | GPT1 |
| PWM V high / bridge B input 1 | P113 GTIOC2A | Arduino D6 | GPT2 |
| PWM V low / bridge B input 2 | P102 GTIOC2B | Pmod2-4 | GPT2 |
| PWM W high (BLDC) | P205 GTIOC4A | Pmod2-7 | GPT4 |
| PWM W low (BLDC) | P301 GTIOC4B | Arduino D10 | GPT4 |
| Driver enable (active high) | P500 | Arduino D4 | GPIO out, low at reset |
| Driver nFAULT (active low) | P105 GTETRGA | Arduino D2 | POEG0 hardware output disable |
| UART TX / RX 115200 8N1 | P411 TXD0 / P410 RXD0 | Arduino D1 / D0 | needs an external 3.3 V USB-UART adapter |
| LED1 heartbeat / LED2 fault | P207 / P206 | on board | |
| User switch S1 | P304 IRQ9 | on board | reserved |
| Debug DAC0 / DAC1 | P014 / P015 | Pmod2-10 / 9 | observer debugging |
| SWD | P108 SWDIO / P300 SWCLK | J8 | |

Pin function groups: GPT channels 0-3 use the `GPT1` pin function, channel 4 and GTETRG the `GPT0` group (`pin_data.c`). The P105/GTETRGA pin-function selection is **[VERIFY]**.

## Wiring - stepper (two H-bridges)

    RA6T3 signal   Driver signal
    ----------------------------------------
    P409 (D5)      bridge A input 1 (OUT1 half-bridge)
    P408 (D3)      bridge A input 2 (OUT2 half-bridge)
    P113 (D6)      bridge B input 1
    P102 (Pmod2-4) bridge B input 2
    P500 (D4)      driver enable / nSLEEP
    P105 (D2)      driver nFAULT (open drain, pulled up)
    A0             bridge A low-side shunt, leg 1 (reads -I_A at the carrier trough)
    A1             bridge B low-side shunt, leg 1 (reads -I_B)
    A4             shunt ground, Kelvin
    GND            common ground; motor supply 12-24 V to the driver only

Current loop sampling happens at the carrier trough, when both low-side switches of each bridge conduct and the winding current circulates through the leg-1 shunt (signed). For a common-return shunt per bridge use the quarter-period sampling topology instead.

## Wiring - BLDC (3-phase inverter)

    RA6T3 signal   Inverter signal
    ----------------------------------------
    P409 / P408    UH / UL
    P113 / P102    VH / VL
    P205 / P301    WH / WL
    P500           gate driver enable
    P105           gate driver nFAULT
    A0 / A1 / A2   U / V / W low-side shunts
    A4             shunt ground, Kelvin
    A3             bus voltage divider (optional)

## Protection chain

1. Software: every ADC frame is checked against `max_phase_current_a`; a trip kills PWM through POEG0 (software disable) and drops the enable pin (`Fault_Raise`).
2. Hardware: the driver's nFAULT pulls GTETRGA low -> POEG0 disables all GTIOC outputs within one PWM edge, independent of software.
3. Optional (not wired yet): ACMPHS2 on the PGA outputs -> POEG for a comparator-based over-current trip [DESIGN, follow-up].
4. Bench: current-limited supply (0.5 A at first), motor disconnected for the first power-up.
