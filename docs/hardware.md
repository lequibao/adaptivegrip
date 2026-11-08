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
