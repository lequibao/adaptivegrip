# Power stage and current sensing hardware for an RA6T3-driven prototype (stepper dual H-bridge or 3-phase BLDC/PMSM), 100 mOhm low-side shunts, 12-24 V, up to ~4 A

Scope note: MCU is the Renesas RA6T3 (3.3 V logic, 12-bit ADC12 with 3 sample-and-hold units and 3 PGAs, GPT timers with POEG). All figures below are datasheet/user-manual numbers with the source URL inline. Where a PDF was unreadable through the fetch tool I extracted its text locally (pdftotext) from the same URL; the URL cited is the document's URL. Items I could not verify are listed under "Gaps".

---

## KQ1 - Dual H-bridge options that accept direct PWM per half-bridge, with current-sense output or an accessible low-side shunt

### Takeaway
For a two-phase bipolar stepper driven from an MCU, the realistic choices are (a) integrated full-bridge ICs that expose a per-bridge low-side SENSE/LSS/PGND pin where you can put your own 100 mOhm shunt (L6205/L6206, A4950, DRV8313-style, DRV8412 with GND_X pins), (b) ICs with a built-in current mirror (DRV8873 IPROPI 1/1100, DRV8874 450 uA/A, DRV8876 1000 uA/A, MP6550 100 uA/A, BTS7960 kILIS 8500) that give a unipolar magnitude only, or (c) a gate driver + discrete FETs (DRV8701 with 20 V/V shunt amp; IR2104/IR2184 half-bridge drivers with 520/400 ns internal dead time). All integrated bridges insert their own dead time, so the MCU only needs one PWM per half-bridge (IN1/IN2) or PWM+DIR; only the 6-input gate-driver route (FD6288/EG2133-style) needs MCU-side complementary PWM with dead time.

### Cited Findings

**TI DRV8871 (single full bridge, 3.6 A peak)**
- 6.5 V to 45 V operating voltage and up to 3.6 A peak current; PWM input frequency range 0-200 kHz (abs. max table); at 200 kHz usable duty is 16-84 %; input pulses need >= 800 ns to be detected (400 ns typical) — [TI DRV8871 datasheet](https://www.ti.com/document-viewer/DRV8871/datasheet)
- Current limit is set by a resistor on ILIM (V_ILIM constant 59/64/69 kV min/typ/max at 1 A; 25 us PWM off-time; 2 us blanking); 15-18 kOhm on ILIM disables regulation — [TI DRV8871 datasheet](https://www.ti.com/document-viewer/DRV8871/datasheet)
- Pin list is GND, IN2, IN1, ILIM, VM, OUT1, PGND, OUT2 — there is no IPROPI/SO current-output pin — [TI DRV8871 pin functions](https://ti.com/document-viewer/DRV8871/datasheet/pin-configuration-and-functions-slvscy85577)

**TI DRV8873 (10 A peak, IPROPI)**
- 4.5 V to 38 V operating (40 V abs max); 10 A peak; RDS(on) HS+LS 150 mOhm at 25 C; PH/EN, PWM (IN1/IN2) and independent half-bridge control modes; nFAULT pin; "Supports 1.8-V, 3.3-V, 5-V Logic Inputs"; IPROPI "approximates the current through the high-side FETs" — [TI DRV8873 product page](https://www.ti.com/product/DRV8873)
- IPROPI ratio is typically 1/1100 of the current in both high-side FETs — [TI DRV8873 datasheet, internal current sense](https://ti.com/document-viewer/DRV8873/datasheet/internal-current-sense-and-current-regulation-t4785026-40)

**TI DRV8874 (IPROPI, low-side mirror)**
- Current-mirror scaling factor A_IPROPI = 450 uA/A typ; scaling error +/-30 mA below 0.4 A, +/-7.5 % 0.4-1 A, +/-6 % 1-2 A, +/-5.5 % 2-4 A — [TI DRV8874 datasheet, electrical characteristics](https://www.ti.com/document-viewer/DRV8874/datasheet/electrical-characteristics-md-electchar)
- IPROPI (uA) = (I_LS1 + I_LS2) x A_IPROPI, i.e. it mirrors the two low-side FETs; "if the bridge is in the brake, slow-decay state, then the current out of IPROPI is only proportional to one of the low-side MOSFETs" — [TI DRV8874 datasheet, current sensing](https://www.ti.com/document-viewer/DRV8874/datasheet/current-sensing-t4623489-16)
- Recommended PWM frequency on EN/IN1 and PH/IN2: 0 to 100 kHz; current-regulation off-time 25 us — [TI DRV8874 recommended operating conditions](https://ti.com/document-viewer/DRV8874/datasheet/recommended-operating-conditions-md-roc-sf1-sf2-sf1)

**TI DRV8876 (3.5 A peak, IPROPI)**
- Peak output current 3.5 A; A_IPROPI = 1000 uA/A; scaling error +/-4 % over 0.5-2 A; R_IPROPI ~ 2.5 kOhm for a 2.5 V ADC range and 1 A trip — [TI DRV8876 datasheet, current sense and regulation](https://www.ti.com/document-viewer/DRV8876/datasheet/current-sense-and-regulation-x9274)
- Generic sizing rule from TI: R_IPROPI(kOhm) <= V_ADC(V) / (I_TRIP(A) x A_IPROPI(uA/A)) — [TI E2E FAQ: how to configure IPROPI](https://e2e.ti.com/support/motor-drivers-group/motor-drivers/f/motor-drivers-forum/1013146/faq-how-to-configure-ipropi-and-current-sensing)

**TI DRV8412 / DRV8432 (dual full bridge, direct PWM per half-bridge)**
- Operating supply up to 52 V; DRV8412: 2 x 3 A continuous / 2 x 6 A peak in dual full-bridge mode, 6 A continuous / 12 A peak in parallel mode; up to 500 kHz PWM; RDS(on) 110 mOhm at 25 C; each half-bridge has independent supply and ground pins — [TI DRV8412 product page](https://ti.com/product/DRV8412)
- Datasheet (SLES242H): PVDD_X recommended 0-50 V (52.5 V abs); logic VIH min 2.0 V (max 3.6 V) on PWM_A..D and M1-M3, VIL max 0.8 V, so 3.3 V logic drives it directly; VREG/FAULT pull-up level 3.3 V; dead time between HS and LS FETs t_DT 5.5 ns typ (resistive load, 5 A); OTW and FAULT are open-drain active-low; M1-M3 select dual full bridge with cycle-by-cycle (CBC) current limit, OC-latching shutdown, or parallel full bridge; OC_ADJ example 27 kOhm -> 9.7 A threshold — [TI DRV8412 datasheet PDF](https://www.ti.com/lit/ds/symlink/drv8412.pdf)
- Datasheet on shunts: "Because each half bridge has independent supply and ground pins, a shunt sensing resistor can be inserted between PVDD to PVDD_X or GND_X to GND... A high side shunt resistor between PVDD and PVDD_X is recommended... If low side sensing has to be used, a shunt resistor value of 10 mOhm or less or sense voltage 100 mV or less is recommended" — [TI DRV8412 datasheet PDF](https://www.ti.com/lit/ds/symlink/drv8412.pdf)

**TI DRV8701 (gate driver + external 4-FET H-bridge, integrated shunt amp)**
- Shunt amplifier gain 20 V/V (18-22 V/V for 50 < V_SP < 200 mV; 16-24 V/V for 10-50 mV); output offset V_OFF 50 mV typ (50-250 mV); SO can source 5 mA, max 1 nF load; overcurrent flagged when V(SP-SN) > 1 V; "during brake (slow decay) mode... current is not flowing through the sense resistor, SO does not represent the motor current" — [TI DRV8701 datasheet](https://www.ti.com/product/DRV8701/datasheet)

**ST L298 (legacy dual bridge)**
- Operating supply up to 46 V; total DC current up to 4 A; commutation frequency 25-40 kHz at 2 A; each bridge has a SENSE pin for an external resistor, which "not of a wire wound type, must be grounded near the negative pole of Vs that must be near the GND pin of the I.C." — [ST L298 datasheet (NUS mirror)](https://www.ece.nus.edu.sg/ee3032/html/Common/L298datasheet.pdf)

**ST L6205 / L6206 (dual DMOS full bridge, PowerDIP/PowerSO/SO)**
- L6205: operating supply 8 to 52 V; 5.6 A peak / 2.8 A DC; operating frequency up to 100 kHz; cross-conduction protection; separate SENSEA and SENSEB pins (voltage range -1 to +1 V DC, -6/+6 V pulsed < t_rr); logic VIH 2 V min / VIL 0.8 V max (3.3 V compatible); inputs IN1A/IN2A/ENA and IN1B/IN2B/ENB — [ST L6205 datasheet (MIT mirror)](https://courses.csail.mit.edu/6.141/spring2014/pub/labs/GeneralInfo/component-datasheets/Full-Bridge-Driver-L6205n.pdf)
- L6206: same 8-52 V / 5.6 A peak / 2.8 A DC / 100 kHz; dead-time protection 0.5-1 us (t_d = 1 us typ); internal blanking on SENSE pins 1 us; SENSE DC range about -1 to +1 V; adds non-dissipative overcurrent detection — [ST L6206 datasheet (Mouser)](https://www.mouser.com/datasheet/2/389/l6206-954790.pdf) and [electronicsdatasheets mirror](https://www.electronicsdatasheets.com/download/61000.pdf?format=pdf)

**Toshiba TB67H451FNG**
- 50 V, 3.5 A, PWM chopper-type brushed DC driver; pin 7 RS is the motor-current sense pin where the sense resistor connects; peak current set by R_RS and V_REF — [Mouser TB67H451FNG page](https://www.mouser.com/toshiba-tb67h451fng-motor-driver) and [Toshiba datasheet](https://toshiba.semicon-storage.com/info/datasheet_en_20201217.pdf?did=70454)

**MPS MP6550**
- 1.8 V to 22 V, 2 A H-bridge; ISET current ratio 95/100/105 uA/A; current trip at V_ISEN 500 mV rising / 400 mV falling; on trip the bridge enters slow decay with both low-side FETs on — [MPS MP6550 datasheet (RS mirror)](https://docs.rs-online.com/67b6/A700000013717563.pdf), [Mouser MP6550 PDF](https://www.mouser.lt/pdfDocs/MP6550.pdf)

**Infineon BTS7960 / BTN7960 (IBT-2 hobby module)**
- Current sense ratio k_ILIS = I_L / I_IS, nominal 8500; with R_IS = 1 kOhm, V_IS = (I_L / 8.5 A) V — [Arduino forum quoting datasheet](https://forum.arduino.cc/t/bts7960-current-sensing-how-to-use-it/973355)
- PWM capability up to 25 kHz with active freewheeling; during a fault IS switches to a fixed I_IS(lim) current — [BTS7960 datasheet copy](https://www.scribd.com/document/495969945/BTS7960-v1-1-2004-12-07), [knowledge-base article](https://industrialmonitordirect.com/blogs/knowledgebase/bts7960-high-side-current-sensing-and-fault-detection-explained)
- A user measured IS readings about 30 % below the datasheet typical, so per-unit calibration is needed — [Arduino forum IBT-2 thread](https://forum.arduino.cc/t/bts7960-btn7960n-ibt-2-motor-drive-module/1142926/6)

**Allegro A4950**
- VBB 8-40 V; +/-3.5 A peak; logic VIN(1) 2.0 V min / VIN(0) 0.8 V max (3.3 V compatible); IBB spec given at f_PWM < 30 kHz; LSS pin = power return and sense-resistor connection; sense voltage on LSS must stay within +/-500 mV; I_TripMAX = V_REF / (10 x R_S), V_REF 0-5 V; fixed off-time 25 us (16-34); blank time 2-4 us; crossover delay t_COD 50-500 ns; mixed decay = fast for 50 % of t_off then slow; brake = both inputs high (slow decay); BOM example 0.25 Ohm 2512 1 W for V_REF = 5 V, I_OUT = 2 A; "a diagonal pair of source and sink FET outputs are enabled and current flows through the motor winding and the optional external current sense resistor, RS" — [Allegro A4950 datasheet](https://www.allegromicro.com/-/media/files/datasheets/a4950-datasheet.pdf)

**IR2184 / IR2104 half-bridge gate drivers (discrete H-bridge route)**
- IR2184: 600 V floating channel; gate supply 10-20 V; 1.4 A / 1.8 A source/sink; "3.3V and 5V input logic compatible" (VIH 2.7 V min, VIL 0.8 V max); single IN plus /SD, internal complementary HO/LO with dead time DT 280/400/520 ns (min/typ/max); t_on 680 ns, t_off 270 ns; logic/power ground +/-5 V offset — [IR2184 datasheet PD60174-D](https://www.thierry-lequeu.fr/data/IR2184.pdf)
- IR2104: typical dead time 520 ns, IN + /SD inputs — [IRS2104 datasheet (DigiKey)](https://mm.digikey.com/Volume0/opasdata/d220001/medias/docus/8880/IRS2104PBF.pdf)

**Three-phase gate drivers used on low-cost boards (also usable for two H-bridges = 4 half-bridges with two chips)**
- FD6288Q (Fortior): 250 V three-phase gate driver, built-in dead time 200 ns, 1.5 A / 1.8 A drive, 3.3 V/5 V logic compatible, shoot-through prevention, QFN-24 — [LCSC FD6288Q](https://www.lcsc.com/product-detail/Gate-Drivers_Fortior-Tech-FD6288Q_C328453.html), [FD6288 datasheet (MEV)](https://shop.mev-elektronik.com/wp-content/uploads/FD6288.pdf); sibling FD6287T text says an external dead time longer than the internal one takes precedence — [FD6287T datasheet (translated)](https://www.mikrocontroller.net/attachment/686145/FD6287T_fortiorEnglish.pdf)
- EG2133 (EG Micro): VCC 4.5-20 V, bootstrap to 300 V, 1.2 A / 1.4 A, built-in dead-time control (value not published on the listing), HIN active-high, /LIN active-low, 5 V and 3.3 V input compatible (VIH 2.5 V, VIL 1 V), TSSOP-20 — [LCSC EG2133](https://www.lcsc.com/product-detail/C190343.html)

**Dead time on the MCU side**
- The RA6T3 GPT has "Automatic addition of dead time" (GTDTCR dead-time control register, GTDVU/GTDVD values) and an "output pin disable function by dead time error" — [RA6T3 Group User's Manual: Hardware, R01UH0998EJ0140](https://www.renesas.com/en/document/mah/ra6t3-group-users-manual-hardware)

### Inferences
- For a 2-phase stepper at <= 4 A/phase from 12-24 V, the ICs that let you place your own 100 mOhm shunt per bridge are L6205/L6206 (SENSE pins, +/-1 V range), A4950 (LSS pin, +/-500 mV limit -> 100 mOhm is fine up to 4 A = 400 mV), and the triple half-bridge DRV8313 (PGND1-3, +/-500 mV) if you only need 3 half-bridges. DRV8412 technically allows a GND_X shunt but TI's own guidance (<= 10 mOhm or <= 100 mV) rules out 100 mOhm at 4 A on that part.
- The IPROPI/ISET/IS mirrors (DRV8873/8874/8876, MP6550, BTS7960) are unipolar magnitudes of the FET current; they cannot give signed winding current without the commanded direction, and the DRV8874/DRV8701 notes show they are not valid during slow-decay recirculation.
- All integrated bridges above generate their own dead time (DRV8412 5.5 ns, L6206 0.5-1 us, A4950 crossover 50-500 ns, IR2184 400 ns), so a single GPT output per half-bridge (or IN1/IN2 pair) is sufficient; only the FD6288/EG2133 class needs 6 MCU outputs, where the GPT's automatic dead time should be used and set >= the driver's internal value.
- Widely available hobby modules in this list: IBT-2 (BTS7960), L298N boards, and Adafruit/clone DRV8871 breakouts; of these only the IBT-2 and L298N expose a current signal/sense pin.

### Gaps
- TB67H451FNG maximum PWM input frequency and VIH: the Toshiba PDF did not render through the fetch tool; not verified.
- BTS7960 operating supply range (commonly quoted 5.5-27.5 V) and IN/INH 3.3 V threshold were not confirmed from the Infineon datasheet (download blocked).
- DRV8874 peak current rating (6 A is commonly quoted) was not in the pages retrieved; only the scaling-error table up to 4 A was.
- DRV8871 logic VIH/VIL were not in the retrieved pages.
- No source was found for a DRV8701-based ready-made module.

---

## KQ2 - 3-phase inverter boards with accessible gate PWM inputs and phase/low-side shunts, and which could hang off the FPB-RA6T3 Arduino headers

### Takeaway
The best-documented low-cost candidates are ST's X-NUCLEO-IHM07M1 (L6230, 8-48 V, 2.8 A peak, three 0.33 Ohm shunts, op-amp gain 1.53, 3 PWM + 3 EN inputs), X-NUCLEO-IHM16M1 (STSPIN830, 7-45 V, 1.5 Arms, 0.33 Ohm shunts, MODE pin for 3-PWM or 6-input drive), X-NUCLEO-IHM08M1 (discrete FETs, 8-48 V, 15 Arms, 10 mOhm shunts, gain 5.18), TI BOOSTXL-DRV8323RS (15 A, 6 PWM inputs, SPI-set gains 5-40 V/V) and the AliExpress DRV8302 board (5.5-45 V, 15 A, 5 mOhm shunts, gain 12.22). Renesas' own MCI-LV-1 (12-48 V, 10 Arms, 10 mOhm shunts, gain 20 with AVCC/2 offset) is the closest match to the RA6T3 ADC but uses Renesas CPU-board connectors, not Arduino headers. The FPB-RA6T3 Arduino header only exposes one complementary GPT pair (GTIOC1A/1B), so boards that need 3 PWM + 3 EN are the ones that fit without wiring to the breakout headers.

### Cited Findings

**FPB-RA6T3 board facts (for the "can it drive it" question)**
- R7FA6T3BB3CFM, 200 MHz Cortex-M33, 64-pin LQFP; Arduino Uno R3/R4 connectors; two Pmod connectors; native pin access via two 32-pin headers (not fitted); on-board 5 V -> 3.3 V LDO with 2.0 A built-in limit; IOREF = 3.3 V; VIN pin is NC — [FPB-RA6T3 User's Manual R20UT5525EG0100](https://www.renesas.com/en/document/mat/fpb-ra6t3-users-manual)
- Arduino header mapping (Table 8): D3 = P408 (GTIOC1B), D5 = P409 (GTIOC1A), D6 = P113 (GTIOC2A), D9 = P403 (GTIOC3A), D10 = P301 (GTIOC4B), D11 = P109 (GTIOC1A), D12 = P110 (GTIOC1B), D13 = P111; A0 = P000 (AN000), A1 = P001 (AN001), A2 = P002 (AN002), A3 = P004 (AN004), A4 = P003 (AN007), A5 = P013 (AN011) — [FPB-RA6T3 User's Manual](https://www.renesas.com/en/document/mat/fpb-ra6t3-users-manual)
- In the RA6T3 pin table P003 carries AN007/PGAVSS000, and the PGAs are on AN000-AN002 with PGAVSS000 as the shared differential reference — [RA6T3 User's Manual: Hardware](https://www.renesas.com/en/document/mah/ra6t3-group-users-manual-hardware)

**ST X-NUCLEO-IHM07M1 (L6230)**
- 8-48 V nominal; 2.8 A peak (1.4 Arms); operating frequency up to 100 kHz; non-dissipative overcurrent detection; cross-conduction protection; 3-shunt/1-shunt via J5/J6; JP1 = pull-up (bias) insertion in current-sense circuit, JP2 = op-amp gain modification; Arduino UNO R3 connector can be mounted — [ST UM1943](https://dl.btc.pl/kamami_wa/x_nucleo_ihm07m1_um1943.pdf), [ST product page](https://www.st.com/en/evaluation-tools/x-nucleo-ihm07m1.html)
- Schematic: shunts R43/R44/R45 = 0.33 Ohm 1 W (BOM: Panasonic ERJ1TRQFR33U, 2512); op-amp TSV994IPT, input network 680 Ohm / 2.2 kOhm with 2.2 kOhm feedback, "Overall AV = 1.53"; bias pull-up R1 2.2 kOhm to 3V3 via JP1; VBUS divider 169 k / 9.31 k; bulk C15 100 uF 63 V; SMBJ48A Transil on the supply — [ST UM1943](https://dl.btc.pl/kamami_wa/x_nucleo_ihm07m1_um1943.pdf)
- Control signals: L6230 IN1/IN2/IN3 driven by UH/VH/WH PWM on PA8/PA9/PA10, EN1/EN2/EN3 on PC10/PC11/PC12 (ST morpho CN7 pins 1-3), DIAG/EN to PA6/PA11/PB14 (BKIN), current feedback PhA/PhB/PhC on PA0/PC1/PC0, VBUS on PA1, CPOUT on PA12, CURRENT REF on PB4 — [ST UM1943](https://dl.btc.pl/kamami_wa/x_nucleo_ihm07m1_um1943.pdf)
- L6230 OCP is internal (no external resistor); fault pulls DIAG low, wired to the Nucleo BKIN timer input to disable PWM immediately — [ST UM1943](https://dl.btc.pl/kamami_wa/x_nucleo_ihm07m1_um1943.pdf)
- Third-party config confirms shunt 0.33 Ohm and current-sense gain -1.53 (inverted) for this board — [NuttX nucleo-f302r8 board doc](https://nuttx.apache.org/docs/12.4.0/platforms/arm/stm32f3/boards/nucleo-f302r8/index.html)

**ST X-NUCLEO-IHM08M1 (L6398 gate drivers + STL220N6F7 FETs)**
- 8-48 V nominal; 15 Arms output current; overcurrent detection and protection at 30 Apeak; 3-shunt/1-shunt jumpers J5/J6; L6398 "logic inputs are CMOS/TTL compatible down to 3.3 V"; STL220N6F7 = 60 V N-channel; OCP generates a fault on BKIN (PA6/PA11/PB14) — [ST UM1996](https://www.st.com/resource/en/user_manual/um1996-getting-started-with-xnucleoihm08m1-lowvoltage-bldc-motor-driver-expansion-board-based-on-stl220n6f7-for-stm32-nucleo-stmicroelectronics.pdf)
- Current-sense parameters table: shunt 0.010 Ohm, amplifying network gain 5.18, overcurrent network gain 0.01 V/A, expected OC threshold 30 A, active-low; PWM UH/VH/WH on PA8/PA9/PA10 (TIM1_CH1-3); FOC jumper setting JP1 and JP2 closed, J5/J6 on 3-Sh, remove C3/C5/C7; 6-step: JP1/JP2 open — [ST UM1996](https://www.st.com/resource/en/user_manual/um1996-getting-started-with-xnucleoihm08m1-lowvoltage-bldc-motor-driver-expansion-board-based-on-stl220n6f7-for-stm32-nucleo-stmicroelectronics.pdf)
- Shunt power rating conflicts between documents: UM1996 BOM lists "1/2W 10 m SHUNT RESISTOR 10%" while the ST BOM file lists 0.01 Ohm 3 W 1 % 2512 — [ST UM1996](https://www.st.com/resource/en/user_manual/um1996-getting-started-with-xnucleoihm08m1-lowvoltage-bldc-motor-driver-expansion-board-based-on-stl220n6f7-for-stm32-nucleo-stmicroelectronics.pdf) vs [ST X-NUCLEO-IHM08M1 BOM](https://www.st.com.cn/resource/en/bill_of_materials/x-nucleo-ihm08m1_bom.pdf)
- Community worked example: op-amp output biased ~1.65-1.71 V; 1 A in 10 mOhm = 10 mV x 5.18 + 1.71 = 1.762 V — [ST community thread](https://community.st.com/stm32-mcus-motor-control-34/x-nucleo-ihm08m1-op-amp-current-calculation-148200)

**ST X-NUCLEO-IHM16M1 (STSPIN830)**
- 7-45 V dc nominal; up to 1.5 Arms; over-current, short-circuit and interlocking protections; 3-shunt or 1-shunt; STSPIN830 has a MODE pin to choose "6 inputs (one for each power switch) or a more common 3 PWM direct-driving inputs" — [ST DB3828 P-NUCLEO-IHM03 data brief](https://static.rapidonline.com/pdf/10-7066_v1.pdf)
- UM2415: "the mounted resistor of 330 mOhm allows an up to 1 A reading without distortion. For better performance at 1.5 A, you should reduce the shunt resistor value to 100 mOhm" and the op-amp gain must be retuned — quoted in [ST community thread](https://community.st.com/stm32-mcus-motor-control-34/question-on-motor-parameter-measurement-using-x-nucleo-ihm16m1-1-5a-rms-limit-161534); original document [ST UM2415](https://www.st.com/resource/en/user_manual/um2415-getting-started-with-the-xnucleoihm16m1-threephase-brushless-motor-driver-board-based-on-stspin830-for-stm32-nucleo-stmicroelectronics.pdf)
- Third-party config: shunt 0.33, gain -1.53 (inverted), VBUS gain 9.31k/(9.31k+169k); PWM U/V/W on PA8/PA9/PA10, enables PB13/PB14/PB15, EN_FAULT PB12, currents PA1/PB1/PB0, VBUS PA0 — [NuttX nucleo-g431rb board doc](https://nuttx.apache.org/docs/latest/platforms/arm/stm32g4/boards/nucleo-g431rb/index.html)

**TI BOOSTXL-DRV8323RS (BoosterPack, not Arduino)**
- 15 A three-phase drive stage, DRV8323RS gate driver + CSD88599Q5DC power blocks, 15 A continuous / 20 A peak, three integrated current shunt amplifiers — [TI BOOSTXL-DRV8323RS tool page](https://www.ti.com/tool/BOOSTXL-DRV8323RS)
- DRV8323 shunt amplifier gain is adjustable 5, 10, 20, 40 V/V (SPI on the RS variant; 4-level GAIN pin on the RH) — [BOOSTXL-DRV8323Rx user guide SLVUB01](https://www.ti.com/lit/pdf/slvub01), [DRV8323 datasheet summary](https://dtsheet.com/model/4369459)
- Supply: user guide says 6 to 54 V; the C2000 setup page says 6 to 40 V and 65 V abs max for the IC — [SLVUB01](https://www.ti.com/lit/pdf/slvub01) vs [TI SPRUJ26A setup page](https://www.ti.com/document-viewer/lit/html/SPRUJ26A/GUID-9DCFD243-F72E-4515-9322-1E72E2C4FD91)
- Header signals: INHA/INLA/INHB/INLB/INHC/INLC, ENABLE (logic low = sleep), nFAULT (pulled low in fault), ISENA/ISENB/ISENC, VSENA/B/C and VSENVM, nSCS/GAIN, 3.3 V LaunchPad supply — [SLVUB01](https://www.ti.com/lit/pdf/slvub01)

**TI BOOSTXL-DRV8305EVM**
- DRV8305: three bidirectional current-shunt amplifiers with SPI-selectable gain and adjustable offset; logic VIL 0-0.8 V, VIH 2-5 V (3.3 V compatible); board carries an LMR16006 buck for 3.3 V — [TI BOOSTXL-DRV8305EVM](https://www.ti.com/tool/boostxl-drv8305evm), [DRV8305 datasheet](https://www.ti.com/document-viewer/ja-jp/DRV8305/datasheet/specifications)
- A user reports 0.007 Ohm shunts and that the power-on gain appeared to be 20 V/V rather than the 10 V/V in the manual — [TI E2E thread](https://e2e.ti.com/support/motor-drivers-group/motor-drivers/f/motor-drivers-forum/1212790/boostxl-drv8305evm-default-power-on-current-shunt-amplifier-gain-seems-to-be-20v-v-rather-than-10v-v-as-expected)

**AliExpress DRV8302 "15 A" board**
- 5.5-45 V dc; 15 A without heatsink; on-board three-phase current amplifier gain 12.22, full scale +/-27 A — [SimpleFOC community: DRV8302 board](https://community.simplefoc.com/t/high-power-drv8302-board-support-15a/32)
- Two sense paths: DRV8302 on-chip amps (GAIN pin: low = 10 V/V, high = 40 V/V) and on-board op-amps, both on 5 mOhm shunts — [SimpleFOC community: two sets of shunt amplifiers](https://community.simplefoc.com/t/drv8302-board-implements-two-sets-of-shunt-amplifiers/4373)
- SimpleFOC example uses shunt 0.005 Ohm, gain 12.22, IOUTA/B/C with inverted phase currents — [SimpleFOC low-side current sense docs](https://docs.simplefoc.com/low_side_current_sense), [SimpleFOC DRV8302 connection](https://docs.simplefoc.com/drv8302_connection)

**ODrive v3.6 (DRV8301)**
- Shunt 0.0005 Ohm; DRV8301 current-sense gain options 10/20/40/80 — [NuttX odrive36 board doc](https://nuttx.apache.org/docs/12.5.1/platforms/arm/stm32f4/boards/odrive36/index.html); two low-side shunts per axis fed to the DRV8301 amplifiers; one user found true current was 74 % of the reading at gain 40 due to via resistance in the sense path — [ODrive forum](https://discourse.odriverobotics.com/t/location-of-shunt-resistors-on-odrive-3-6/6332)

**SimpleFOC Mini (DRV8313)**
- Official spec: DRV8313, 8-24 V, 2.5 A max per phase, on-board 3.3 V LDO, 26 x 21 mm — [SimpleFOCMini GitHub](https://github.com/simplefoc/SimpleFOCMini); retailers list 8-30 V — [Elecrow listing](https://www.elecrow.com/simple-foc-mini-v1-0-drv8313-dc-brushless-motor-driver-board-foc-control-driver-svpwm-control-dc-8-30v-module.html)
- DRV8313: 8-60 V, 2.5 A peak per half-bridge, inputs IN1-3 + EN1-3, nFAULT and nRESET, dead time 90 ns, OCP 5 A typ (3 A min) with 5 us deglitch, VIL 0.6/0.7 V; low-side sources exit on separate PGND1/2/3 pins "to allow the use of a low-side current-sense resistor on each output"; PGND voltage must not exceed +/-500 mV — [TI DRV8313 datasheet](https://www.ti.com/lit/ds/symlink/drv8313.pdf)

**SimpleFOC Shield v2 / v3 (Arduino form factor)**
- v2.x: L6234, max 35 V, 2 A (5 A peak), inline current sensing with INA240, +/-3.3 A or +/-5 A configurable; v3.x: DRV8313, 35 V, 2 A (3 A peak), inline ACS712 +/-5 A, fault/reset pins exposed — [SimpleFOC shield showcase](https://docs.simplefoc.com/arduino_simplefoc_shield_showcase); example inline config 10 mOhm shunt, 50 V/V gain, phase B inverted — [SimpleFOC v2.2.2 inline docs](https://olddocs.simplefoc.com/v2.2.2/inline_current_sense)

**Infineon shields**
- BLDC-SHIELD_IFX007T: three IFX007T half-bridges with "status flag diagnosis with current sense capability"; "due to the limited pinout of the Arduino shield all IS pins of the three devices are connected together" — [Infineon BLDC shield page](https://infineon.com/cms/en/product/evaluation-boards/bldc-shield_ifx007t), [user manual notes via Mouser](https://www.mouser.com/datasheet/2/196/Infineon_Motor_Control_Shield_with_BTN8982TA_for_A-2997788.pdf)
- BTN8982TA shield: 8-18 V nominal (6-40 V max), controlled by IN and INH logic signals — [Infineon BTN8982 shield user manual](https://www.mouser.com/datasheet/2/196/Infineon_Motor_Control_Shield_with_BTN8982TA_for_A-2997788.pdf)

**Renesas MCI-LV-1**
- Input DC 12-48 V (DC jack / power connector), 5 V from the CPU board; rated output AC 10 Arms (heatsink strongly recommended above 5 A); 1-/2-/3-shunt detection; shunt resistor 10 mOhm; PWM logic: lower and upper arm positive logic; DC bus and 3-phase voltage detection by resistor division (0-48 V); overcurrent detection 21.4 A for AVCC = 3.3 V (32.4 A for 5 V); current amp default gain 20x, switchable to 10x via JP5/JP7/JP9/JP10/JP14/JP15; Vout = Iin x Rs x G + AVCC/2; JP8/JP11 select 1-shunt; CPU board connectors CN3/CN4 — [MCI-LV-1 User's Manual R12UZ0092EJ0120](https://www.renesas.com/en/document/mat/mci-lv-1-users-manual)
- Parts: ISL89401 100 V 1.25 A half-bridge drivers, RJK1054DPB 100 V / 20 A / 22 mOhm FETs; listed CPU boards include MCB-RA6T3 — [Renesas MCI-LV-1 page](https://www.renesas.com/en/design-resources/boards-kits/mci-lv-1)

### Inferences
- Arduino-header fit for the FPB-RA6T3: the header offers complementary A/B outputs from only GPT channel 1 (D5/D11 = GTIOC1A, D3/D12 = GTIOC1B), plus single-ended GTIOC2A (D6), GTIOC3A (D9) and GTIOC4B (D10). That is enough for "3 PWM + 3 enable" boards (IHM07M1, IHM16M1 in 3-PWM MODE, DRV8313/SimpleFOC Mini, DRV8302 in its 3-PWM mode) but not for six independent, dead-time-controlled complementary outputs; a 6-input board (IHM08M1-style, BOOSTXL-DRV8323, FD6288/EG2133 boards) should be wired to the native J3/J4 breakout headers instead.
- The X-NUCLEO boards route their EN lines (PC10-PC12) and several signals to the ST morpho connector, which the FPB-RA6T3 does not have, so even the "Arduino-compatible" ST boards need a few jumper wires.
- Current-sense outputs of IHM07M1 (gain 1.53 on 0.33 Ohm, bias from 3V3) and IHM16M1 land at ~0.5 V/A around a mid-rail bias, i.e. they are already sized for a 3.3 V ADC and can go straight into AN000-AN002 (A0-A2) without the PGA.
- MCI-LV-1 is electrically the best match (3.3 V AVCC, AVCC/2-offset outputs, 10 mOhm x 20 = 0.2 V/A) but needs an adapter from CN3/CN4 to the FPB pins; its 10 mOhm shunts do not satisfy the "100 mOhm" constraint, though a 10 mOhm/20x board gives the same 0.2 V/A as 100 mOhm/2x.

### Gaps
- IHM08M1: I could not confirm from the extracted UM1996 text whether the three low-side gate inputs are independently driven (true 6-PWM) or enable-gated on this board; check the UM1996 schematic (L6398 LIN connections).
- BOOSTXL-DRV8323RS shunt resistor value is not stated in the user-guide text I extracted (TI hardware files SLVC691 needed).
- L6230 (IHM07M1) and IFX007T/BTN8982 logic-input VIH values were not retrieved, so 3.3 V compatibility for those is inferred from use with 3.3 V STM32/XMC boards, not from a datasheet number.
- No datasheet-level data was found for the generic EG2133/FD6288 Chinese inverter boards (shunt values, amplifier gains vary by seller).
- Renesas MCK/MCB-RA6T3 kit (which pairs MCB-RA6T3 with MCI-LV-1) was not researched in detail.

---

## KQ3 - Shunt sizing with 100 mOhm: voltage, power, ratings, derating, TCR, paralleling, Kelvin connection

### Takeaway
A 100 mOhm shunt gives 100 mV/A and dissipates I^2 x 0.1 W: 25 mW at 0.5 A, 0.4 W at 2 A, 1.6 W at 4 A. With a 50 % derating rule, a 1 W 2512 metal-strip part is good to ~2.2 A continuous, a 2 W part to ~3.2 A, a 3 W part to ~3.9 A; 0805 (0.125 W) and 1206 (0.25 W) parts are only good to ~0.8 A and ~1.1 A. Two 100 mOhm 1 W resistors in parallel (50 mOhm) halve the dissipation and allow ~4.5 A at 50 % derating. Use metal-strip (TCR < 20-75 ppm/C) parts and a 4-wire/Kelvin trace layout.

### Cited Findings
- Vishay WSLS2512 (Power Metal Strip, 0.01-0.1 Ohm): 1.0 W at 70 C; derating curve linear from 100 % at 70 C to 0 % at 170 C; element TCR < 20 ppm/C, component TCR (incl. terminal) +/-75 ppm/C; inductance 0.5-2 nH; thermal EMF < 3 uV/C; short-time overload 5 x rated power for 5 s; operating range -65 to +170 C — [Vishay WSLS2512 datasheet](https://www.vishay.com/docs/30123/wsls2512.pdf)
- Vishay WSL2512 (standard) is 1 W at 70 C; "for values above 0.1 Ohm derate linearly to 80 % rated power at 0.5 Ohm" (so a 0.1 Ohm part keeps full rating) — [Vishay WSL 0.1 Ohm datasheet copy](https://mfgdatasheets.nlight.net/25-05640%20Vishay%20WSL%200.1OHM.pdf)
- Vishay WSL0805 0.1 Ohm = 0.125 W; WSL1206 0.1 Ohm = 0.25 W; WSL2010 = 0.5 W; WSLP high-power variants reach 1 W in 1206 and 0.5 W in 0805 — [DigiKey WSL product highlight](https://www.digikey.be/nl/product-highlight/v/vishay-dale/wsl-current-sense-resistors-for-engineers-only) and [Vishay WSL/WSLP overview](https://www.vishay.com/docs/49581/pl4667278-2604-powermetalstrip-resistors_v06.pdf)
- TT Electronics LR series 2512 0.1 Ohm 1 %: 2 W at 70 C, derating to 0 W at 150 C — [datasheets.com LRC-LR2512LF-01-R100-F](https://www.datasheets.com/tt-electronics/lrclr2512lf01r100f)
- Bourns CRM2512 thick film: 2 W at 70 C; Bourns CRE2512: 2 W / 3 W at 70 C depending on version — [DigiKey Bourns power resistor PTM](https://www.digikey.com/en/ptm/b/bourns-inc/power-resistor), [Bourns CRE2512 datasheet](https://sy-dep-epc-lpc.web.cern.ch/components/datasheets/epc-lpc%20(converters)/CRE2512-FZ-R001E-3_Shunt%20Bourns.pdf)
- KOA: when terminal-part temperature exceeds the rated terminal temperature, power must be derated per the derating curve (i.e. derating is by terminal temperature, not ambient) — [KOA PSL2 datasheet](https://www.koaspeer.com/pdfs/PSL2.pdf)
- Through-hole metal strip: Vishay LVR03 3 W, 0.005-0.2 Ohm, 0.1 Ohm part LVR03R1000FE70 listed at 50 ppm/C but marked obsolete at some distributors — [Vishay LVR datasheet](https://sy-dep-epc-lpc.web.cern.ch/components/datasheets/epc-lpc%20(converters)/LVR03%20-%20Power%20resistor%20-%20VISHAY.pdf), [Octopart LVR03R1000FE70](https://octopart.com/part/vishay/LVR03R1000FE70); Bourns PWR4412-2S through-hole shunt 0.005-0.1 Ohm, 3 W (PWR4412-2SCR1000J, 20 ppm/C) and PWR4413CR100F 3 W; Bourns PWR220T TO-220 thick film 0.1 Ohm 1 % is a 20 W part — [Bourns current-sense information sheet](https://www.mouser.lt/pdfdocs/bourns_power_resistors_current_sense_information_sheet.pdf)
- Boards in KQ2 use: 0.33 Ohm 1 W 2512 (IHM07M1), 10 mOhm 3 W 2512 (IHM08M1 BOM), 0.25 Ohm 2512 1 W (A4950 app example) — [ST UM1943](https://dl.btc.pl/kamami_wa/x_nucleo_ihm07m1_um1943.pdf), [ST IHM08M1 BOM](https://www.st.com.cn/resource/en/bill_of_materials/x-nucleo-ihm08m1_bom.pdf), [Allegro A4950 datasheet](https://www.allegromicro.com/-/media/files/datasheets/a4950-datasheet.pdf)
- Sense-pin voltage limits that bound the shunt value: DRV8313 PGND +/-500 mV; A4950 LSS +/-500 mV; L6205/L6206 SENSE -1 to +1 V; DRV8412 recommends <= 10 mOhm or <= 100 mV for low-side sensing — [TI DRV8313](https://www.ti.com/lit/ds/symlink/drv8313.pdf), [Allegro A4950](https://www.allegromicro.com/-/media/files/datasheets/a4950-datasheet.pdf), [ST L6205](https://courses.csail.mit.edu/6.141/spring2014/pub/labs/GeneralInfo/component-datasheets/Full-Bridge-Driver-L6205n.pdf), [TI DRV8412](https://www.ti.com/lit/ds/symlink/drv8412.pdf)
- Kelvin/4-terminal: Vishay WSK four-terminal construction "provides two benefits: improved current measurement repeatability and improved TCR performance"; notched construction reduces in-circuit copper in the measurement — [Mouser/Vishay article "Making Sense of Current Sensing"](https://www.mouser.in/en/newsroom/publicrelations_techarticle_curentsensemonitoring_2015final); in low-ohm parts "contact resistance and the terminations resistance may be greater than that of the resistive element itself" — [Vishay VCS1610 datasheet](https://datasheet.eeworld.com.cn/view/19314067.html); layout pitfall example: "excess length of thin high resistance track in series with sense resistor" — [ADI/LT Journal LTC4210 article](https://wcm-cce.cldnet.analog.com/media/en/technical-documentation/tech-articles/lt-journal-article/LTC4210_0903_Mag.pdf)
- TCR and self-heating background for current sensing (why metal strip beats thick film) — [DigiKey/Vishay article on TCR for current sensing](https://www.digikey.ca/en/articles/temperature-coefficient-of-resistance-for-current-sensing)
- L298 guidance: sense resistor must not be wire-wound and must be grounded near the supply negative and IC GND — [ST L298 datasheet](https://www.ece.nus.edu.sg/ee3032/html/Common/L298datasheet.pdf)

### Inferences (computed from P = I^2 R, R = 0.1 Ohm)
- Signal: 100 mV/A -> 50 mV at 0.5 A, 100 mV at 1 A, 200 mV at 2 A, 300 mV at 3 A, 400 mV at 4 A.
- Dissipation per 100 mOhm shunt: 0.5 A = 0.025 W; 1 A = 0.10 W; 1.5 A = 0.225 W; 2 A = 0.40 W; 2.5 A = 0.625 W; 3 A = 0.90 W; 3.5 A = 1.225 W; 4 A = 1.60 W.
- Max continuous current vs resistor rating, I = sqrt(k x P / 0.1 Ohm):

| Package / rating (at 70 C) | Example part | 100 % rating | 50 % derated |
|---|---|---|---|
| 0805, 0.125 W | Vishay WSL0805R1000 | 1.12 A | 0.79 A |
| 1206, 0.25 W | Vishay WSL1206R1000 | 1.58 A | 1.12 A |
| 2010 / 1206-HP, 0.5 W | WSL2010, WSLP0805 | 2.24 A | 1.58 A |
| 2512, 1 W | WSL2512/WSLS2512 | 3.16 A | 2.24 A |
| 2512, 2 W | TT LR2512, Bourns CRM2512 | 4.47 A | 3.16 A |
| 2512 3 W / TH 3 W | Bourns CRE2512 3 W, PWR4412, LVR03 | 5.48 A | 3.87 A |
| TH 5 W | 5 W metal-strip/ceramic | 7.07 A | 5.0 A |

- Two 100 mOhm in parallel = 50 mOhm: each resistor carries I/2 and dissipates I^2 x 0.025 W (0.4 W each at 4 A, 0.8 W total); with two 1 W parts at 50 % derating the pair handles 4.47 A; the signal drops to 50 mV/A (200 mV at 4 A). Match the two parts' TCR and give both a Kelvin tap at the common copper, otherwise the current split is set by trace resistance.
- Derating to 50 % is a reasonable prototype rule because the datasheet curves reach 0 W at 150-170 C and the rating assumes a defined copper pad; motor-driver boards run warm and the 2512 copper area rarely matches the datasheet's.
- Keep the shunt voltage at full load (400 mV at 4 A) inside the driver's sense-pin limit (fine for DRV8313/A4950 +/-500 mV and L620x +/-1 V; not for DRV8412).

### Gaps
- Thermal resistance (C/W) figures for 2512 metal-strip parts on typical pad areas were not retrieved, so self-heating temperature rise is not quantified.
- Thick-film 2512 TCR numbers (LR/CRM series) were not retrieved.
- Current (2026) stock status of LVR03/PWR4412 0.1 Ohm parts was not verified (one aggregator flags them obsolete).

---

## KQ4 - Current-sense amplifiers for bidirectional low-side sensing into a 3.3 V ADC vs the RA6T3 internal PGA; gain recommendation for 100 mOhm and +/-4 A

### Takeaway
The RA6T3 PGA has a pseudo-differential mode whose output is Gain x (Vin - PGAVSS) + 0.5 x AVCC with gains 1.5/2.333/4.0/5.667 and input ranges +/-0.5/+/-0.4/+/-0.2/+/-0.15 V, so a 100 mOhm shunt at +/-4 A (+/-0.4 V) can go straight into AN000-AN002 at gain 2.333 (output 1.65 V +/- 0.93 V) with no external amplifier; the single-ended PGA mode cannot (input must stay above ~0.05 x AVCC and is unipolar). Dedicated amplifiers (INA240 20-200 V/V, 400 kHz; INA181/185 20-200 V/V, 350 kHz; INA199 50-200 V/V, 14-80 kHz; MAX40056 300 kHz) all have minimum gains of 20-50 V/V, which saturate a 3.3 V output at only ~0.8 A with a 100 mOhm shunt; they suit 5-20 mOhm shunts. For 100 mOhm and +/-4 A an external stage needs a gain of about 3.5-4 V/V (op-amp difference amp), or use two 100 mOhm in parallel (50 mOhm) with PGA gain 4.0.

### Cited Findings

**Renesas RA6T3 ADC12 / PGA**
- RA6T3 datasheet feature list: 12-bit ADC12 with sample-and-hold circuits x 3 and programmable gain amplifier x 3 — [RA6T3 Group datasheet (Mouser copy)](https://www.mouser.com/datasheet/2/698/1-3237569.pdf)
- Hardware manual (R01UH0998EJ0140, Rev 1.40): "Up to three programmable gain amplifiers (PGAs) can be used in each unit"; "Pins that accept differential inputs are PGAVSS000 for AN000 to AN002"; single-ended gain settings PnGAIN[3:0]: x2.000, 2.500, 2.667, 2.857, 3.007 (printed), 3.333, 3.636, 4.000, 4.444, 5.000, 5.714, 6.667, 8.000, 10.000, 13.333; differential gains PnDG[1:0]: x1.5, x2.333, x4.0, x5.667 — [RA6T3 User's Manual: Hardware](https://www.renesas.com/en/document/mah/ra6t3-group-users-manual-hardware)
- PGA output voltage (Table 33.27): Single mode = Gain x Vin; Differential mode = Gain x (Vin - Vs) + 0.5 x AVCC, with Vin = AN000-AN002 and Vs = PGAVSS00 — [RA6T3 User's Manual: Hardware](https://www.renesas.com/en/document/mah/ra6t3-group-users-manual-hardware)
- Pseudo-differential electrical limits (Table 42.44): PGAVSS input range -0.5 to +0.3 V; AIN - PGAVSS range +/-0.5 V at G = 1.5, +/-0.4 V at G = 2.333, +/-0.2 V at G = 4.0, +/-0.15 V at G = 5.667 — [RA6T3 User's Manual: Hardware](https://www.renesas.com/en/document/mah/ra6t3-group-users-manual-hardware)
- Single-ended PGA input range (Table 42.43): min about 0.046 x AVCC0 at G = 2.000 falling to ~0.023 x AVCC0 at G = 3.636; max 0.45 x AVCC0 at G = 2.000, 0.212 x AVCC0 at G = 4.000, 0.06 x AVCC0 at G = 13.333; offset error 8 mV max; gain error 1.0-2.0 % max — [RA6T3 User's Manual: Hardware](https://www.renesas.com/en/document/mah/ra6t3-group-users-manual-hardware)
- Usage rules: "When the PGA is used with differential input enabled, a negative voltage can be input for AN000 to AN002 and PGAVSS000"; "all PGA amplifiers in each unit must be set to differential input"; with differential disabled "the associated PGAVSS pin must be connected to AVSS0" — [RA6T3 User's Manual: Hardware](https://www.renesas.com/en/document/mah/ra6t3-group-users-manual-hardware)
- Abs. max analog input on P000-P007 when PGA pseudo-differential is enabled: -0.3 to AVCC0 + 0.3 V, and -0.8 V to AVCC0 + 0.3 V on P003/P007 (the PGAVSS pins) — [RA6T1 datasheet showing the same ADC12 IP, R01DS0375](https://www.farnell.com/datasheets/3161376.pdf) (RA6T3 datasheet table not extracted; see Gaps)
- PGA supply current 1 mA typ (3 mA max) per channel — [RA6T1 datasheet](https://www.farnell.com/datasheets/3161376.pdf) (same IP family; verify for RA6T3)
- ACMPHS can take "IVCMP2: ... input through the PGA. IVCMP3: ... input of PGA output" (Table 33.26 notes), so the comparator can watch the amplified shunt signal — [RA6T3 User's Manual: Hardware](https://www.renesas.com/en/document/mah/ra6t3-group-users-manual-hardware)

**TI INA240**
- Gains A1 = 20, A2 = 50, A3 = 100, A4 = 200 V/V; -3 dB bandwidth 400 kHz (all gains), 2 % THD+N bandwidth 100 kHz; slew rate 2 V/us; CM range -4 to 80 V; DC CMRR 132 dB, AC CMRR 93 dB at 50 kHz; offset +/-25 uV max; supply 2.7-5.5 V; output swing to VS - 0.2 V max and GND + 10 mV max; REF1/REF2 pins set the output midpoint (both to VS/2 or a reference for bidirectional, both to GND for unidirectional); "Enhanced PWM rejection... provides increased attenuation of large common-mode dV/dt transients" — [TI INA240 datasheet PDF](https://www.ti.com/lit/ds/symlink/ina240.pdf), [TI INA240 datasheet (HTML)](https://www.ti.com/document-viewer/INA240/datasheet)

**TI INA181 / INA185 / INA199 / INA214 / INA253**
- INA181: gains 20/50/100/200 V/V; 350 kHz (A1); offset +/-150 uV max; CM -0.2 to +26 V; REF pin offsets the output for bidirectional use; TI recommends tying REF to the ADC reference/ground node to avoid ground-offset error — [TI INA181 datasheet](https://www.ti.com/lit/gpn/INA181)
- INA185: gains 20/50/100/200 V/V; 350 kHz (A1), 60-350 kHz across gains; offset +/-55 uV max; CM -0.2 to +26 V; 2.7-5.5 V; SOT-563 — [TI INA185 product page](https://www.ti.com/product/INA185)
- INA199: gains 50/100/200 V/V; bandwidths 14/30/80 kHz; CM -0.3 to 26 V; offset +/-150 uV; 2.7-26 V supply — [TI INA199 product page](https://www.ti.com/product/INA199)
- INA214: gain 100 V/V; 30 kHz; offset +/-60 uV; CM -0.3 to 26 V; INA210-215 family gains 200/500/1000/50/100/75 V/V — [TI INA214 product page](https://www.ti.com/product/INA214)
- INA253: integrated 2 mOhm shunt (0.1 %, 3 nH), 100/200/400 mV/A, 350 kHz, CM -4 to 80 V, +/-0.4 % system gain error — [TI INA253 datasheet](https://www.ti.com/document-viewer/INA253/datasheet)

**ADI/Maxim MAX40056**
- Bidirectional with PWM rejection; input CM -0.1 to +65 V with -5 V to +70 V protective immunity; 300 kHz -3 dB bandwidth; 2.7-5.5 V supply; datasheet lists settling 500 ns after 0-50 V, 500 V/us edges at V_SENSE = 0; DigiKey lists "2 us PWM edge recovery (1 %)"; CMRR ~140 dB DC, ~60 dB with +/-500 V/us edges, 70 dB AC at 100 kHz — [MAX40056 datasheet (ADI)](https://wcm-cce.cldnet.analog.com/media/en/technical-documentation/data-sheets/MAX40056F-MAX40056U.pdf), [DigiKey MAX40056 highlight](https://www.digikey.dk/da/product-highlight/m/maxim-integrated/max40056faua-bidirectional-current-sense-amplifier)

**Op-amp based stages on reference boards**
- IHM07M1: TSV994 non-inverting network, overall gain 1.53 on 0.33 Ohm, bias pull-up to 3V3; IHM08M1: gain 5.18 on 10 mOhm with ~1.65 V bias; MCI-LV-1: gain 20 (or 10) on 10 mOhm with AVCC/2 offset — [ST UM1943](https://dl.btc.pl/kamami_wa/x_nucleo_ihm07m1_um1943.pdf), [ST UM1996](https://www.st.com/resource/en/user_manual/um1996-getting-started-with-xnucleoihm08m1-lowvoltage-bldc-motor-driver-expansion-board-based-on-stl220n6f7-for-stm32-nucleo-stmicroelectronics.pdf), [MCI-LV-1 UM](https://www.renesas.com/en/document/mat/mci-lv-1-users-manual)
- TI TIDA-010023 low-side shunt reference design uses TLV9001/TLV9064 op amps and a TLV1701 comparator with < 1.25 us settling — [TI TIDA-010023](https://www.ti.com/tool/TIDA-010023)

### Inferences
- Internal PGA, pseudo-differential, is the direct answer to "can the PGA take a 0-400 mV low-side shunt signal": yes, but only in differential mode. With 100 mOhm and +/-4 A: G = 2.333 (range +/-0.4 V) -> ADC sees 1.65 V +/- 0.933 V = 0.717-2.583 V, i.e. ~233 mV/A, ~289 LSB/A, ~3.5 mA/LSB at 12 bits. For +/-2 A full scale use G = 4.0 (+/-0.2 V) -> 400 mV/A, ~2 mA/LSB. With two 100 mOhm in parallel (50 mOhm), +/-4 A = +/-0.2 V matches G = 4.0 exactly (400 mV/A on 50 mOhm) and halves shunt dissipation.
- Constraints of the internal PGA route: only AN000-AN002 (A0-A2 on the FPB header) have PGAs and they share one PGAVSS000 reference pin (P003 = A4), so all three shunts' ground ends must be Kelvin-routed to one star point tied to PGAVSS000, and all three PGAs must be in differential mode together. The 8 mV offset spec (single mode; differential spec row not captured) is ~80 mA at 100 mOhm, so plan an offset calibration at zero current.
- The single-ended PGA mode is unsuitable: its minimum input (~0.15 V at AVCC0 = 3.3 V and G = 2) and unipolar transfer function cannot represent negative shunt voltage without an external bias that would consume most of the range.
- External CSA route: INA240A1 at 3.3 V supply swings about +/-1.55 V around mid-rail, i.e. +/-77 mV input = +/-0.77 A at 100 mOhm; to reach +/-4 A with INA240A1 the shunt must be <= ~19 mOhm (20 mOhm gives +/-80 mV = +/-1.6 V). Keeping 100 mOhm therefore implies a discrete difference amplifier (TLV906x-class) with gain ~3.5-3.9 V/V and REF = 1.65 V; INA181/185 (also min gain 20) have the same limitation; INA199/214 are too slow (14-80 kHz) for center-of-PWM sampling at 20 kHz with ~1-2 us windows.
- INA240/MAX40056 PWM rejection matters for inline (phase) shunts; for low-side shunts the common-mode voltage stays near ground, so an ordinary op amp or the internal PGA is adequate and PWM rejection is not the deciding spec.

### Gaps
- RA6T3-specific PGA electrical values that were only confirmed from the RA6T1 datasheet (abs. max input while differential enabled, PGA supply current) should be re-checked in the RA6T3 datasheet (the Mouser PDF timed out).
- PGA differential-mode offset and gain-error limits (Table 42.44 page 2) were not captured in my extraction.
- PGA bandwidth/settling time is not specified in the extracted tables; its effect on the minimum sampling window is unknown.
- FSP r_adc documentation retrieved does not mention PGA configuration, so FSP support for the RA6T3 PGA differential mode was not verified.
- INA240 settling-time value was not cleanly extracted (a 0.5 % settling entry of 9.6 for the A1 appears in the table; unit not captured).

---

## KQ5 - ADC sampling timing relative to PWM for low-side shunts; minimum low-side on-time vs RA6T3 conversion time; 2-shunt vs 3-shunt; H-bridge states that expose winding current and how to obtain signed current

### Takeaway
A low-side shunt only carries phase current while its low-side FET is on, so the ADC must be triggered at the center of the low-side on window (the PWM zero vector / carrier trough for center-aligned PWM), after dead time and ringing have settled; reference designs budget ~1-1.25 us settling and the RA6T3 converts AN000-AN002 in 0.52 us (0.26 us sampling) at 50 MHz ADCLK, so the practical minimum low-side on-time is ~1.5-2 us (3-4 % of a 50 us period). Two shunts suffice if the third current is reconstructed from ia + ib + ic = 0, three shunts let you drop whichever phase has the shortest low-side window. For an H-bridge, one common low-side shunt sees only the magnitude during active (diagonal) states and sees zero during low-side slow decay and a reversed voltage during fast decay; per-leg shunts (one per half-bridge) with complementary drive expose the signed winding current in both shunts simultaneously during the low-side recirculation state, which is the recommended structure.

### Cited Findings
- Low-side shunts sit between the low-side MOSFETs and ground; a shunt carries phase current only while its low-side MOSFET is on; the ADC is triggered at the center of the PWM duty cycle "when all phases are grounded"; ADC-PWM synchronisation is "very very important"; higher PWM frequency leaves less time for the ADC to read during the low-side ON window; typical rule of thumb 20 kHz; Renesas (UNO R4) support is marked "TBD" in SimpleFOC — [SimpleFOC low-side current sensing](https://docs.simplefoc.com/low_side_current_sense)
- ST AN4076: "the current flows in the shunt resistor only during the on-time of the low-side switch" and the filter cannot be too strong because it limits "the minimum duty cycle applicable... for keeping the current reading possible" — [ST AN4076](https://www.st.com/resource/en/application_note/an4076-two-or-three-shunt-resistor-based-current-sensing-circuit-design-in-3phase-inverters-stmicroelectronics.pdf)
- Microchip: signal-conditioning bandwidth should be "usually at least 500 kHz so the settling time is small and the low-side transistor on-time can be short" — [Microchip MCAF current measurement](https://microchiptech.github.io/mcaf-doc/7.0.2/algorithms/foc/current_measure.html)
- TI TIDA-010023 low-side shunt FOC design: "< 1.25 us settling time" and full-swing settling "close to 1 us" — [TI TIDA-010023](https://www.ti.com/tool/TIDA-010023)
- Two-leg sensing "must be performed at the minimum to obtain accurate information on each of the three winding currents"; three-shunt sensing can alternate phase pairs; single/two-shunt are harder in overmodulation — [TI TIDA-00778 design guide TIDUCY7](https://ti.com/lit/pdf/TIDUCY7)
- With two shunts the third current is always computed from the same two phases; with three shunts the best two are picked by voltage-vector angle; duty must stay below 100 % so both currents can be read during low-side on-time — [TI E2E C2000 thread](https://e2e.ti.com/support/microcontrollers/c2000-microcontrollers-group/c2000/f/c2000-microcontrollers-forum/151591/3-phase-current-measurement-with-shunts)
- Single-shunt reconstruction requires a minimum active-vector width; TI compares compare values against a "Minwidth" and reconstructs the unmeasurable phase from the other two — [TI SPRACT7](https://www.ti.com/document-viewer/lit/html/SPRACT7)
- RA6T3 ADC12: conversion time 0.52 us/channel at ADCLK = 50 MHz; for AN000-AN002 with the dedicated S&H not in use, 0.52 us conversion including 0.26 us sampling (13 states); high-precision channels 0.80 us (27 states); sampling-state register range 5-255 states; channel-dedicated sample-and-hold circuits for AN000-AN002 with 4-255 states, default 24 states (20 ns/state at 50 MHz = 0.48 us); "Dedicated sample-and-hold function with optional constant sampling and 3 channels"; PCLKC = 1 to 50 MHz — [RA6T3 User's Manual: Hardware](https://www.renesas.com/en/document/mah/ra6t3-group-users-manual-hardware)
- FSP: sample-and-hold on channels 0-2, states 4-255 default 24; sample-state counts 7-255 — [Renesas FSP ADC module docs](https://renesas.github.io/fsp/group___a_d_c.html)
- Renesas RA6T2/RA6T3 sensorless vector-control application note: GPT channels in "Triangle-wave PWM mode 3", A/D conversion "synchronized with carrier synchronized interrupt" via a direct GPT link, hardware-trigger single scan, phase current via FIFO — [Renesas RA6T2 app note, page 21 (manualslib)](https://www.manualslib.com/manual/3107362/Renesas-Ra6t2.html?page=21)
- RA6T3 GPT: "Generation of dead times in PWM operation", automatic dead-time addition, GTDTCR/GTDVU/GTDVD registers — [RA6T3 User's Manual: Hardware](https://www.renesas.com/en/document/mah/ra6t3-group-users-manual-hardware)
- H-bridge decay paths (TI SLVA321): fast decay = disable the energizing FETs and enable the opposing FETs (synchronous) or let diodes conduct (asynchronous), with a dead time where "inductive load existing current is carried by either body diodes or external Schottky diodes"; slow decay = disable the high-side energizing FET and enable the opposing low-side FET so current circulates through the two low-side switches (decay constant L/R with R = 2 x low-side RDS(on)); slow decay can equally be done with both high-side FETs — [TI SLVA321 Current Recirculation and Decay Modes](https://www.ti.com/lit/an/slva321/slva321.pdf)
- A4950: in drive "a diagonal pair of source and sink FET outputs are enabled and current flows through the motor winding and the optional external current sense resistor, RS"; brake = both low-sides on (slow decay) — [Allegro A4950 datasheet](https://www.allegromicro.com/-/media/files/datasheets/a4950-datasheet.pdf)
- DRV8701: SO (single low-side shunt amplifier) "does not represent the motor current" in brake/slow decay because current does not flow through the sense resistor — [TI DRV8701 datasheet](https://www.ti.com/product/DRV8701/datasheet)
- DRV8874: IPROPI mirrors the sum of both low-side FET currents and in slow decay reflects only one low-side MOSFET — [TI DRV8874 current sensing](https://www.ti.com/document-viewer/DRV8874/datasheet/current-sensing-t4623489-16)
- Stepper-driver patents describe that in fast decay "the voltage across inductor is negative, which poses a problem for current detection", requiring a separate sense path — [US 11171587](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/11171587)
- DRV8313 exposes PGND1/2/3 separately so each half-bridge can have its own low-side shunt — [TI DRV8313 datasheet](https://www.ti.com/lit/ds/symlink/drv8313.pdf)
- ST/TI boards sample bidirectionally around a mid-rail: IHM08M1 output = 1.65 V + I x 0.01 x 5.18; MCI-LV-1 Vout = I x Rs x G + AVCC/2 — [ST community](https://community.st.com/stm32-mcus-motor-control-34/x-nucleo-ihm08m1-op-amp-current-calculation-148200), [MCI-LV-1 UM](https://www.renesas.com/en/document/mat/mci-lv-1-users-manual)

### Inferences
- Timing budget on the RA6T3 at 20 kHz (50 us period, center-aligned): minimum low-side window ~ dead time (0.1-1 us depending on driver) + ringing/amplifier settling (~1 us per TIDA-010023/Microchip) + ADC sampling (0.26 us default, or 0.48 us with the dedicated S&H at 24 states) -> about 1.5-2.5 us, i.e. keep the low-side duty >= ~4-5 % (high-side duty <= 95-96 %). Trigger the ADC from the GPT at the carrier trough (counter underflow in triangle mode), where all low-sides are on in a 3-phase inverter.
- Use the three dedicated S&H circuits (AN000-AN002) to sample the three shunts simultaneously at the trough; this avoids the skew that sequential conversion (3 x 0.52 us) would introduce. The PGAs are on exactly these three channels, so the "PGA + S&H + hardware trigger" chain is self-contained on A0-A2.
- 2-shunt vs 3-shunt: with 2 shunts only phases A/B are measured and C = -(A+B), so the minimum-window constraint applies to both measured phases every cycle (no escape at high modulation); with 3 shunts the firmware can select the two phases with the longest low-side windows per sector, pushing usable modulation higher. For a stepper (two independent H-bridges) the 3-phase trick does not apply; each bridge is its own two-leg problem.
- H-bridge signed current: (1) One common low-side shunt per bridge (L298/L6205/A4950 SENSE/LSS style): the shunt sees +|I| in both diagonal drive states (current always flows the same way through the common return), ~0 during low-side slow decay (current circulates between the two low-side FETs), and a reversed/negative voltage during fast decay (current returns through the opposite leg). Sign must be taken from the commanded direction and the sample must be timed in the active state (mid on-time of the driving diagonal), which is the single-shunt problem with minimum-pulse limits. (2) One shunt per half-bridge (DRV8313-style PGND1/2/3, or discrete bridges with two leg shunts): with complementary (locked anti-phase) drive both low-sides are on at the carrier trough, the winding current flows down through one leg shunt and up through the other, so shunt A reads +I and shunt B reads -I simultaneously; a mid-rail bidirectional front end (internal PGA differential mode or REF = 1.65 V) returns the signed current directly, with the second shunt as a redundant/averaging reading. For a bipolar stepper this needs four leg shunts (two per bridge), or two shunts (one per bridge, say leg A of each) if one accepts a single reading per bridge.
- If a single-sense-pin bridge IC with internal current regulation (A4950/TB67H451/L6206) is used, its own chopper will use the shunt for peak-current limiting; the MCU can still read the same node, but its reading is valid only during the drive state, and the IC's blanking times (A4950 2-4 us, L6206 1 us) hint at the ringing duration to expect.

### Gaps
- AN4076's numeric shunt/gain dimensioning procedure and its minimum-duty-cycle example were not retrievable (the ST PDF download timed out; only the quoted sentences from search snippets are confirmed).
- The RA6T3 PGA bandwidth/settling time is not specified in the retrieved tables, so the settling term in the timing budget is based on external-amplifier reference designs, not the internal PGA.
- No primary source was found that explicitly tabulates "which H-bridge switching states expose the winding current to a low-side shunt"; the state table above is derived from the SLVA321 decay-path descriptions and the A4950/DRV8701/DRV8874 statements.
- Carrier frequency, dead time value and exact GPT trigger point used in the Renesas RA6T3 sensorless application note were not readable from the manualslib page.

---

## KQ6 - Protection: hardware overcurrent to kill PWM, gate-driver fault pins, bulk capacitance and flyback at 12-24 V, bench-supply current limiting

### Takeaway
On the RA6T3 the POEG can force the GPT outputs to high impedance from (a) an external GTETRGn pin (gate-driver nFAULT/DIAG/BKIN-type signal, with a selectable noise filter), (b) an ACMPHS comparator interrupt (the comparator can monitor the PGA output), (c) a GPT dead-time error, or (d) software, with no CPU involvement. Driver ICs supply open-drain fault pins (DRV8412 FAULT/OTW, DRV8313 nFAULT at 5 A OCP, L6230 DIAG, DRV8323 nFAULT, MCI-LV-1 21.4 A OC output). Bulk capacitance follows C_BULK > dI x T_PWM / dV (TI's example: 200 mA, 50 us, 100 mV -> 100 uF); reference boards use 100 uF/63 V plus a 48 V TVS (SMBJ48A) on the supply. The main bench hazard is regeneration/bus pumping into a supply that cannot sink current.

### Cited Findings
- RA6T3 POEG specifications (Table 19.1): GPT output pins can be disabled when a GTETRGn rising edge or high level is sampled "after polarity and filter selection"; when GTIOCxA and GTIOCxB are both active simultaneously the GPT issues an output-disable request; outputs can be disabled "when an interrupt request is generated by a change in the output results of any of the comparators" (ACMPHS); also on oscillation-stop and by software; noise filter clock PCLKB/1, /8, /32, /128 sampling three times; GTETRGn can also act as GPT external triggers — [RA6T3 User's Manual: Hardware](https://www.renesas.com/en/document/mah/ra6t3-group-users-manual-hardware)
- POEG register detail: "Comparator interrupt detection is activated when any of the POEGGn.CDRE[5:0] registers is 1. When the associated comparator interrupt is generated, the GPT output pins are disabled"; GTETRGA/GTETRGB route to channels 1 and 5; OSTPE/IOCF/PIDF status flags — [RA6T3 User's Manual: Hardware](https://www.renesas.com/en/document/mah/ra6t3-group-users-manual-hardware)
- FSP POEG driver: can use GTETRGA-D to disable GPT outputs; API defines a disable state for "GPT output disabled due to high speed analog comparator or GPT" — [Renesas FSP POEG docs](https://renesas.github.io/fsp/group___p_o_e_g.html), [FSP POEG API](https://renesas.github.io/fsp/group___p_o_e_g___a_p_i.html)
- Renesas RA6T2/RA6T3 motor-control app note: the POEG external input is the overcurrent signal; PWM ports go high-impedance when a low level is detected on GTETRGB — [Renesas RA6T2 app note (manualslib)](https://www.manualslib.com/manual/3107362/Renesas-Ra6t2.html?page=21)
- ACMPHS output can be routed to the ELC as an event and generates an interrupt on output change; ACMPHS can take the PGA output as its input (IVCMP3) — [RA6T3 User's Manual: Hardware](https://www.renesas.com/en/document/mah/ra6t3-group-users-manual-hardware)
- Driver fault outputs: DRV8412 FAULT and OTW are open-drain active-low with internal pull-up to 3.3 V VREG; programmable cycle-by-cycle current limit via OC_ADJ (27 kOhm -> 9.7 A) or latching OC mode — [TI DRV8412 datasheet](https://www.ti.com/lit/ds/symlink/drv8412.pdf); DRV8313 nFAULT, OCP 5 A typ with 5 us deglitch, nRESET clears faults — [TI DRV8313](https://www.ti.com/lit/ds/symlink/drv8313.pdf); L6230 DIAG goes low on internal overcurrent and is wired to BKIN — [ST UM1943](https://dl.btc.pl/kamami_wa/x_nucleo_ihm07m1_um1943.pdf); IHM08M1 hardware OCP at 30 Apeak to BKIN — [ST UM1996](https://www.st.com/resource/en/user_manual/um1996-getting-started-with-xnucleoihm08m1-lowvoltage-bldc-motor-driver-expansion-board-based-on-stl220n6f7-for-stm32-nucleo-stmicroelectronics.pdf); MCI-LV-1 overcurrent detection 21.4 A at AVCC 3.3 V — [MCI-LV-1 UM](https://www.renesas.com/en/document/mat/mci-lv-1-users-manual); DRV8701 OCP when V(SP-SN) > 1 V — [TI DRV8701](https://www.ti.com/product/DRV8701/datasheet); DRV8302 M_OC pin selects cycle-by-cycle limiting vs shutdown — [TI DRV8302 datasheet](https://ti.com/document-viewer/drv8302/datasheet); BOOSTXL-DRV8323RS nFAULT "pulled logic low during a fault condition" — [TI SLVUB01](https://www.ti.com/lit/pdf/slvub01)
- Bulk capacitance (TI SLVAFT0): C_BULK > dI_MOTOR x T_PWM / dV_SUPPLY (ideal-capacitor estimate; worst case at 50 % duty); example 200 mA ripple, 20 kHz (50 us), 100 mV allowed -> 100 uF; measured examples with 120 uF, 270 uF and 600 uF; parasitic wire inductance between supply and board is what forces local capacitance; datasheet minimums are a starting point, final value by system test — [TI SLVAFT0 Bulk Capacitor Sizing](https://www.ti.com/lit/pdf/slvaft0)
- Reference-board practice: X-NUCLEO-IHM07M1 input has C15 100 uF 63 V electrolytic, 100 nF/100 V ceramics and an SMBJ48A-TR Transil across the 8-48 V input — [ST UM1943 BOM](https://dl.btc.pl/kamami_wa/x_nucleo_ihm07m1_um1943.pdf); DRV8412 application schematics show 330 uF and 1000 uF on PVDD — [TI DRV8412 datasheet](https://www.ti.com/lit/ds/symlink/drv8412.pdf)
- Regeneration/bus pumping: on a 54 V bench supply, rapid direction reversals pushed the motor into regeneration and the supply voltage spiked enough to trip protection — [SimpleFOC community thread](https://community.simplefoc.com/t/overcurrent-short-at-sudden-changes-in-target-velocity-velocity-control-current-foc/4908); TI notes supply voltage rises when mechanical energy flows back during deceleration and recommends active braking / bus-current limiting / anti-voltage-surge features — [TI MCF8329A datasheet](https://www.ti.com/document-viewer/MCF8329A/datasheet/GUID-49ABD00C-6C32-40E1-B986-A77095EA3D2B), [TI SLAU948](https://ti.com/document-viewer/lit/html/SLAU948/GUID-959D64FC-C0F1-40DB-8D4B-B10347F74F87); a brake resistor is recommended when the supply cannot absorb power — [NDrive Z1 docs](https://nmotion-docs.pages.dev/hardware/motor-drivers/ndrive-z1/configuration-and-operation/config-and-operation.0.3.2)
- Start-up/stall: the supply must be able to deliver stall current or OCP trips; driver current regulation can soft-start, but limiting too hard can prevent starting — [MPS: Using current regulation in DC motor drivers](https://www.monolithicpower.com/en/learning/resources/using-current-regulation-in-dc-motor-drivers)
- Body-diode/dead-time recirculation handles winding flyback inside the bridge; dead time exists so that current is carried by body diodes or external Schottkys while all FETs are off — [TI SLVA321](https://www.ti.com/lit/an/slva321/slva321.pdf)

### Inferences
- Recommended hardware OCP chain on the RA6T3: shunt -> PGA (differential, mid-rail) -> ACMPHS (IVCMP3) against a DAC/reference threshold -> POEG comparator-interrupt output-disable; in parallel, wire the driver's nFAULT/DIAG to a GTETRGn pin (active-low: use the POEG input polarity inversion and the PCLKB/8-32 noise filter). Both paths bypass software. Use the GPT dead-time-error disable as a third guard when running 6 complementary outputs.
- For 12-24 V and <= 4 A, 100-330 uF of low-ESR electrolytic per bridge (plus 100 nF ceramics at each VM pin) covers the SLVAFT0 estimate with margin for larger current ripple (e.g. 1 A ripple at 20 kHz and 200 mV allowed -> 250 uF). Add a TVS rated just above the maximum bus voltage (SMBJ33A/SMBJ36A for a 24 V bus, as ST uses SMBJ48A for a 48 V bus) and consider a brake-resistor/clamp FET if the mechanism can back-drive the motor.
- Bring-up practice (inference from the regeneration and stall sources): start with the bench supply current limit set to roughly the expected phase current (e.g. 0.5-1 A) and the firmware voltage/current limits low, verify the shunt zero-offset and polarity at standstill, test reversals at low speed while watching the bus voltage, and only then raise the limit toward 4 A; a bench supply in constant-current mode will fold back its voltage, which itself can look like a fault, so the bulk capacitor and TVS should be in place before the first spin.

### Gaps
- The RA6T3 ACMPHS reference-source options (DAC12 channel vs internal reference) and comparator response time were not extracted from the RA6T3 manual.
- No manufacturer source was found that prescribes bench-supply current-limit settings for bring-up; that guidance is inferred.
- TVS part selection for a 24 V bus is an inference by analogy with ST's 48 V choice; no application note with a 24 V example was retrieved.
