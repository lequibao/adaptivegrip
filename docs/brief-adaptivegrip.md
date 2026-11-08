# AdaptiveGrip — RA6T3 Sensorless / Motor-Sensed Robotic Gripper Implementation Prompt

## Mission

You are responsible for implementing a complete working embedded prototype called **AdaptiveGrip** using the **Renesas FPB-RA6T3**.

The project is intentionally simplified to minimize hardware and maximize the technical value of the RA6T3.

The gripper will use:

- **Renesas FPB-RA6T3**
- one motorized moving finger
- one fixed gripping surface
- either:
  - a **bipolar stepper motor**, or
  - a **3-phase BLDC/PMSM motor with an external power driver**
- **100 mΩ current-shunt resistors** available for phase-current measurement
- no load cell
- no piezoelectric slip sensor
- no hydraulic system
- no external force sensor unless explicitly added later

The motor itself must be used as the primary sensing element.

The main technical goal is to detect object contact, estimate motor load / gripping force, and regulate grasp force using electrical measurements and motion behavior.

Do not stop at architecture, pseudocode, TODOs, or recommendations.

Inspect the existing workspace first, preserve its coding patterns, then implement, compile, test, fix errors, document assumptions, and continue milestone by milestone.

---

# 1. Mechanical concept

The mechanism is a single moving finger working against a fixed reaction surface.

```text
                 OBJECT
              +---------+
FIXED PAD  ---|         |
              +----^----+
                   |
                  /
                 /
                /
          MOVING FINGER
              /
             O
           pivot
             |
         transmission
             |
           motor
```

The motor rotates the moving finger toward the fixed pad.

The mechanism may use:

- direct drive
- belt reduction
- gear reduction
- lever linkage

All mechanical ratios must be configurable in firmware.

The project must not assume a specific geometry until measured values are available.

---

# 2. Primary objective

The final system should perform this sequence:

```text
OPEN
  |
  v
CLOSE / APPROACH
  |
  v
detect object contact
  |
  v
estimate load / torque
  |
  v
switch from motion control to grip control
  |
  v
hold object with controlled torque/current
  |
  v
detect excessive load or loss of position
  |
  v
adapt or release safely
```

The project should demonstrate that the RA6T3 can create an adaptive gripper primarily through motor-control intelligence.

---

# 3. Supported motor architectures

The firmware must be structured so either motor architecture can be selected at compile time or configuration time.

## Option A — Bipolar stepper motor

Treat the bipolar stepper as a **2-phase permanent-magnet synchronous motor**.

The motor has:

```text
Phase A: A+ / A-
Phase B: B+ / B-
```

Required power stage:

```text
RA6T3
  |
  +--> H-bridge A --> phase A
  |
  +--> H-bridge B --> phase B
```

The preferred control modes are:

1. conventional current-regulated microstepping for first bring-up
2. 2-phase vector current control
3. sensorless rotor/load-angle estimation as an advanced feature

Do not make advanced sensorless rotor estimation mandatory for the MVP.

## Option B — BLDC / PMSM

Use a normal 3-phase BLDC/PMSM motor.

Required architecture:

```text
RA6T3
  |
  | PWM / phase commands
  v
external 3-phase power driver
  |
  +---- U
  +---- V
  +---- W
        |
      BLDC
```

The RA6T3 must remain responsible for:

- commutation
- current control
- FOC where implemented
- torque command
- contact detection
- grip logic

Do not use a hobby ESC or motor controller that accepts only a throttle/speed command and hides the motor-control loop.

The external board should act primarily as a power stage.

---

# 4. RA6T3 responsibilities

The RA6T3 must be the central controller.

Use its motor-control resources where practical:

- GPT motor-control timers
- PWM generation
- ADC
- programmable gain amplifiers if useful
- high-speed comparators if useful
- DMA/DTC
- interrupt/event controller
- TFU trigonometric accelerator
- SPI / I2C / UART / USB as required

The firmware should be written around the RA6T3's capabilities rather than treating the board as a generic Arduino-style controller.

---

# 5. Current sensing

We have **100 mΩ shunt resistors** available.

The implementation must support external phase-current sensing using these resistors.

For a shunt:

```text
Rshunt = 0.100 ohm
```

the sensed voltage is:

```text
Vshunt = Iphase * Rshunt
```

Examples:

```text
1 A  -> 100 mV
2 A  -> 200 mV
3 A  -> 300 mV
4 A  -> 400 mV
```

Power dissipation:

```text
Pshunt = I^2 * R
```

Examples:

```text
1 A -> 0.10 W
2 A -> 0.40 W
3 A -> 0.90 W
4 A -> 1.60 W
```

Do not assume the available resistor power rating is sufficient.

Create a documented maximum safe current limit based on the actual resistor rating.

If necessary:

- limit current in firmware
- use multiple shunts in parallel
- replace the shunt value later
- use an amplifier/PGA before the ADC

All current-sense scaling must be configurable.

Example:

```c
typedef struct
{
    float shunt_resistance_ohm;
    float current_sense_gain;
    float adc_reference_v;
    uint16_t adc_full_scale;
    float max_phase_current_a;
} current_sense_config_t;
```

---

# 6. Current measurement topology

Support the appropriate sensing topology for the selected motor.

## BLDC

Preferred:

- 2-shunt or 3-shunt phase-current measurement

Possible:

```text
phase U -> shunt -> measurement
phase V -> shunt -> measurement
phase W -> shunt -> measurement
```

or low-side equivalent depending on the driver.

Synchronize ADC acquisition with PWM to avoid switching transients.

Implement offset calibration before motor enable.

## Bipolar stepper

Measure:

```text
phase A current
phase B current
```

Use one shunt per H-bridge phase/current path or the topology appropriate to the selected driver.

The firmware must estimate signed phase current, not only absolute current.

---

# 7. BLDC FOC path

If the BLDC option is selected, implement FOC progressively.

Control chain:

```text
phase currents
     |
     v
Clarke transform
     |
     v
Park transform
     |
     v
Id / Iq controllers
     |
     v
inverse Park
     |
     v
SVPWM
     |
     v
power stage
```

Initial target:

```text
Id_target = 0
Iq_target = commanded torque current
```

Implement:

- phase-current acquisition
- Clarke transform
- Park transform
- current PI controllers
- inverse Park transform
- SVPWM
- electrical-angle generation/estimation
- current limiting
- inverter enable/disable
- driver fault handling
- safe startup
- controlled stop

Use the RA6T3 TFU for trigonometric functions where practical.

---

# 8. BLDC rotor-position modes

Support these modes architecturally:

```c
typedef enum
{
    MOTOR_FEEDBACK_OPEN_LOOP = 0,
    MOTOR_FEEDBACK_HALL,
    MOTOR_FEEDBACK_ENCODER,
    MOTOR_FEEDBACK_SENSORLESS
} motor_feedback_mode_t;
```

However, this project should not assume an encoder exists.

The motor may have:

- Hall sensors
- no sensors
- encoder
- unused Hall sensors

If Hall sensors are physically present but the experiment is intended to be sensorless, the firmware must allow them to remain disconnected.

---

# 9. BLDC sensorless control

Sensorless FOC is an advanced feature.

Implement it only after basic motor drive and current sensing are working.

Possible methods:

- back-EMF observer
- sliding-mode observer
- flux observer
- PLL-based rotor-angle observer
- other appropriate PMSM sensorless estimator

The implementation must explicitly recognize that conventional back-EMF sensorless estimation becomes weak near zero speed.

Therefore:

- do not claim zero-speed rotor-angle accuracy unless it is experimentally demonstrated
- use open-loop startup if required
- transition cleanly from open-loop angle generation to sensorless observer
- log observer confidence / lock state

For gripping at zero speed, current/torque hold may be possible, but reliable absolute rotor position must not be assumed unless the observer supports it.

---

# 10. Bipolar stepper control path

The bipolar stepper should first be made functional with deterministic current-regulated microstepping.

Then implement a more advanced vector-control architecture.

The stepper can be treated as a 2-phase PMSM.

Define:

```text
Ia
Ib
```

and commanded phase-current vector:

```text
Ialpha
Ibeta
```

For normal microstepping:

```text
Ia_target = Imax * sin(theta_cmd)
Ib_target = Imax * cos(theta_cmd)
```

Implement closed-loop phase-current PI control rather than relying only on open-loop PWM duty.

The RA6T3 should therefore directly control the current waveform.

---

# 11. Stepper sensorless load detection

For the stepper path, do not assume phase current alone directly indicates mechanical load.

A current-regulated stepper can maintain nearly constant winding current under different loads.

Mechanical torque depends strongly on rotor/load angle.

Conceptually:

```text
T ~= Kt * I * sin(delta)
```

where:

```text
delta = commanded_field_angle - actual_rotor_angle
```

Without an encoder, actual rotor angle must be estimated if accurate torque estimation is desired.

The project should support progressive sophistication:

### Level 1

Detect contact using:

- commanded position
- expected motion
- current-loop behavior
- voltage demand
- stall / loss-of-synchronism indicators

### Level 2

Estimate rotor/load angle using motor electrical response.

### Level 3

Advanced zero-speed sensorless estimation using saliency / signal injection if feasible.

Level 3 is a stretch goal and must not block the MVP.

---

# 12. Motor-as-sensor concept

No load cell will be used.

The motor itself must provide the sensing information.

Inputs can include:

```text
phase current
Iq
Id
PWM duty / applied voltage
commanded angle
estimated angle
commanded velocity
estimated velocity
position error
observer state
motor electrical parameters
```

The firmware should derive a **load metric**.

Example API:

```c
typedef struct
{
    float estimated_torque_nm;
    float load_metric;
    float contact_confidence;
    bool contact_detected;
} motor_load_estimate_t;
```

Implement this cleanly so the algorithm can evolve.

---

# 13. Contact detection

The gripper must detect when the moving finger reaches an object.

Do not use an external force sensor.

Use multiple electrical/motion indicators where possible.

For BLDC:

```text
Iq rises
+
velocity decreases
+
position / angle stops progressing
+
controller effort rises
```

For stepper:

```text
commanded motion continues
+
estimated load rises
+
voltage/current-control demand changes
+
rotor loses expected phase relationship or motion response
```

Create configurable thresholds.

Example:

```c
typedef struct
{
    float minimum_closing_velocity;
    float load_threshold;
    float torque_threshold_nm;
    float contact_debounce_ms;
    float minimum_close_time_ms;
} contact_detection_config_t;
```

Use state-based detection rather than a single raw-current threshold whenever possible.

---

# 14. Gripper state machine

Implement an explicit state machine.

Required states:

```text
GRIPPER_DISABLED
GRIPPER_HOMING
GRIPPER_OPEN
GRIPPER_APPROACH
GRIPPER_CONTACT
GRIPPER_GRIP
GRIPPER_HOLD
GRIPPER_RELEASE
GRIPPER_FAULT
```

Behavior:

## APPROACH

Move the finger toward the object with limited speed and torque.

## CONTACT

Detect contact using motor-load behavior.

Capture:

```text
contact angle
contact current
contact load metric
contact torque estimate
```

## GRIP

Ramp torque/current smoothly.

Do not jump directly to maximum current.

## HOLD

Maintain a configurable motor torque/current.

## RELEASE

Reduce torque and reopen the finger.

## FAULT

Disable the power stage safely.

---

# 15. Force / torque estimation

Without a load cell, force estimation must be based on a model.

For BLDC FOC:

```text
Tmotor ~= Kt * Iq
```

After reduction:

```text
Tfinger ~= Tmotor * G * eta
```

Approximate contact force:

```text
Fcontact ~= Tfinger / lever_arm
```

More generally:

```text
Fcontact = f(Iq, finger_angle, transmission_geometry)
```

For stepper:

```text
Tmotor ~= Kt * I * sin(delta)
```

if load angle can be estimated.

If load angle cannot be estimated reliably, report:

```text
relative grip level
```

instead of claiming absolute force in newtons.

The software must clearly distinguish:

```text
estimated force
relative load
measured force
```

There is no measured-force sensor in this design.

---

# 16. Mechanical configuration

Centralize all mechanical parameters.

Example:

```c
typedef struct
{
    float motor_to_finger_ratio;
    float transmission_efficiency;
    float finger_length_m;
    float effective_contact_radius_m;
    float finger_zero_angle_rad;
    float finger_min_angle_rad;
    float finger_max_angle_rad;
} gripper_mechanics_config_t;
```

Do not scatter mechanical constants throughout the project.

---

# 17. Object compliance estimation

The project should attempt object compliance estimation using only motor behavior.

After contact:

1. establish a low grip torque/current
2. increment torque/current by a small controlled amount
3. observe additional finger movement or load-angle change

Conceptually:

```text
soft object:
torque increase -> noticeable additional movement

rigid object:
torque increase -> little additional movement
```

Define a relative compliance metric:

```text
Crelative = delta_angle / delta_torque
```

or equivalent load metric.

Classify:

```text
SOFT
MEDIUM
RIGID
UNKNOWN
```

Do not claim a true material modulus.

---

# 18. Slip detection

There is no piezo or tactile slip sensor.

Do not implement fake slip sensing.

Possible motor-only indirect indicators may be investigated:

- sudden reduction in load torque
- unexpected finger motion
- change in required holding current
- object movement causing a motor-angle disturbance

However, motor-only slip detection should be described as experimental.

Do not make it an MVP requirement.

The MVP is successful without explicit slip detection.

---

# 19. Adaptive grip behavior

Initial adaptive behavior should be based on contact and compliance.

Example:

```text
approach object
      |
      v
contact detected
      |
      v
apply low torque
      |
      v
estimate compliance
      |
      +---- soft ----> lower holding current
      |
      +---- rigid ---> moderate holding current
      |
      v
hold safely
```

Future motor-only slip detection may increase grip torque dynamically.

Keep the adaptive layer separate from the motor-control layer.

---

# 20. Control-loop rates

Suggested starting points:

```text
PWM/current control:       10-20 kHz
motor observer:             5-20 kHz
velocity/position control:  500-2000 Hz
gripper state machine:      100-500 Hz
telemetry:                   10-50 Hz
```

All frequencies must be configurable.

---

# 21. Current-control safety

Current is the main actuator and sensing variable.

Implement hard limits for:

```text
maximum phase current
maximum RMS current
maximum Iq
maximum winding current duration
maximum shunt voltage
maximum estimated torque
maximum PWM duty
maximum motor speed
maximum finger angle
maximum grip time
```

With 100 mΩ shunts, explicitly monitor the maximum shunt power implied by the configured current.

Never assume the shunt can safely dissipate arbitrary current.

---

# 22. Overcurrent protection

Use both software and hardware protection where available.

Software:

```text
ADC current threshold
      |
      v
disable PWM
```

Hardware if practical:

```text
shunt voltage
      |
comparator
      |
      v
PWM emergency disable
```

Use RA6T3 comparator / POEG / timer emergency-shutdown capability where appropriate.

The power stage must enter a safe state after a fault.

---

# 23. Homing

Implement a homing procedure.

Preferred possibilities:

### Mechanical stop method

Open finger slowly using low current.

Detect:

```text
movement stops
+
load increases
```

Set this position as OPEN reference.

### Limit switch

If a cheap mechanical switch becomes available, support it.

Do not make a limit switch mandatory.

Homing must use reduced torque/current to avoid damaging the mechanism.

---

# 24. Telemetry

Provide real-time telemetry over:

- USB CDC, or
- UART

Preferred format:

```text
timestamp
motor_type
state
commanded_angle
estimated_angle
motor_velocity
Ia
Ib
Ic if BLDC
Id
Iq
PWM duty
estimated_torque
relative_load
contact_confidence
contact_detected
object_class
fault_flags
```

For the stepper path, report phase A/B currents.

For BLDC, report available phase currents and Id/Iq.

Use a non-blocking telemetry implementation.

---

# 25. Command interface

Provide a simple command interface.

Required commands:

```text
enable
disable
home
open
close
hold
release
set_current <A>
set_torque <Nm>
set_speed <value>
status
faults
clear_fault
```

If force estimation is available:

```text
set_force <N>
```

Only expose `set_force` if the estimator is meaningful.

Otherwise use torque/current commands.

---

# 26. Recommended firmware structure

Adapt to the existing repository if necessary.

Suggested structure:

```text
src/
    main.c

    motor/
        motor_common.c
        motor_common.h

        bldc/
            bldc_control.c
            foc.c
            svpwm.c
            sensorless_observer.c

        stepper/
            stepper_control.c
            stepper_current.c
            stepper_vector.c
            stepper_observer.c

    current/
        current_sense.c
        current_sense.h

    gripper/
        gripper.c
        gripper.h
        gripper_state_machine.c
        contact_detection.c
        load_estimator.c
        compliance_estimator.c
        adaptive_grip.c

    drivers/
        inverter_driver.c
        hbridge_driver.c
        adc_current.c

    system/
        config.c
        telemetry.c
        command.c
        fault_manager.c
```

Do not create unnecessary layers.

---

# 27. Central configuration

Define all important electrical and mechanical parameters in one place.

Example:

```c
typedef enum
{
    MOTOR_TYPE_STEPPER_BIPOLAR = 0,
    MOTOR_TYPE_BLDC
} motor_type_t;

typedef struct
{
    motor_type_t motor_type;

    float shunt_resistance_ohm;
    float current_sense_gain;

    float max_phase_current_a;

    float motor_kt_nm_per_a;
    float phase_resistance_ohm;
    float phase_inductance_h;

    uint8_t pole_pairs;

    float gear_ratio;
    float transmission_efficiency;

    float finger_length_m;
    float contact_radius_m;

    float max_torque_nm;
    float max_finger_angle_rad;

    uint32_t pwm_frequency_hz;

} adaptive_grip_config_t;
```

If a parameter is unknown, document that clearly.

Do not invent motor constants.

Create a procedure for measuring unknown values.

---

# 28. Motor characterization

Before closed-loop force estimation, characterize the chosen motor.

For BLDC, determine or verify:

```text
phase resistance
phase inductance
pole pairs
Kt / Kv if available
current limit
phase order
```

If Kt is unknown but Kv is known, calculate the theoretical relationship and clearly document the assumptions.

If neither is known, provide an experimental characterization procedure.

For stepper, determine:

```text
phase resistance
phase inductance
rated current
step angle
holding torque if available
```

Do not silently assume catalog values for an unidentified motor.

---

# 29. Development sequence

Follow this order.

Do not attempt advanced sensing first.

## Phase 1 — RA6T3 bring-up

Verify:

- project builds
- debugger works
- clocks configured
- telemetry works
- timers run
- ADC reads correctly

## Phase 2 — current sensing

Before motor control:

- configure ADC
- calibrate ADC offsets
- verify 100 mΩ shunt scaling
- inject known current if practical
- verify signed current reconstruction

Do not enable high motor current until this works.

## Phase 3A — stepper basic drive

If stepper selected:

- configure two H-bridges
- energize phase A safely
- energize phase B safely
- implement current limits
- rotate using low-current microstepping
- verify direction

## Phase 3B — BLDC basic drive

If BLDC selected:

- configure power-stage enable
- verify PWM
- verify dead time if required
- verify safe PWM-off state
- identify phase order
- spin motor slowly open-loop

## Phase 4 — closed-loop phase current

Implement current PI control.

Verify target current tracking at low current.

For stepper:

```text
Ia_target
Ib_target
```

For BLDC:

```text
Id_target
Iq_target
```

## Phase 5 — motor torque control

Implement controlled torque/current mode.

Verify:

```text
0 current
small positive torque
larger positive torque
controlled release
```

Do not attach the final gripper until current limiting is proven.

## Phase 6 — mechanical gripper

Attach the moving finger.

Implement:

```text
open
close slowly
manual torque
manual current limit
```

Use conservative limits.

## Phase 7 — contact detection

Implement contact detection from motor/load behavior.

Log all relevant signals.

Tune using several objects.

## Phase 8 — hold mode

After contact:

- stop approach
- transition to grip mode
- ramp current smoothly
- maintain safe holding torque

## Phase 9 — compliance estimation

Test:

```text
foam
plastic container
rigid block
```

Calculate relative compliance.

## Phase 10 — sensorless improvements

Only after a working gripper exists:

### BLDC

implement/refine sensorless observer.

### Stepper

implement/refine rotor/load-angle estimation.

Do not block the project waiting for these features.

---

# 30. MVP definition

The project is successful when:

```text
1. RA6T3 drives the selected motor.

2. Phase current is measured through 100 mΩ shunts.

3. User commands CLOSE.

4. Finger approaches the object.

5. Contact is detected using motor electrical/load behavior.

6. Controller stops position advance.

7. Controller applies a controlled holding current/torque.

8. Different current/torque commands visibly produce different gripping strengths.

9. RELEASE opens the gripper.

10. Fault/current limits reliably shut down the power stage.
```

No load cell is required.

No piezo sensor is required.

No hydraulic system is required.

---

# 31. Stretch goals

Only attempt these after the MVP works.

## BLDC

- sensorless FOC
- observer confidence metric
- smooth open-loop to closed-loop transition
- motor-only torque estimation
- automatic grip-current selection

## Stepper

- vector current control
- load-angle estimation
- sensorless stall/contact detection
- high-frequency injection / saliency-based position estimation
- motor-only torque estimation

## Gripper

- automatic compliance classification
- object-width estimation
- adaptive force selection
- motor-only slip inference
- local display

---

# 32. Tests

Implement host/unit tests for pure math where practical.

Examples:

```text
Clarke transform
Park transform
inverse Park
SVPWM
current conversion
current-limit logic
contact-detection state transitions
compliance calculation
torque calculation
mechanical force calculation
```

Do not fake hardware tests.

Clearly mark tests that require real hardware.

---

# 33. Documentation

Maintain:

```text
README.md
docs/hardware.md
docs/bringup.md
docs/engineering-log.md
```

Document:

- exact motor used
- exact driver
- power supply
- shunt resistance
- shunt power rating
- current-sense amplifier gain
- ADC scaling
- PWM frequency
- current-loop frequency
- motor constants
- mechanical transmission
- finger length
- current limits
- observed contact behavior
- observer performance
- known limitations

---

# 34. Wiring documentation

Provide an exact wiring table.

Example for BLDC:

```text
RA6T3 signal       External signal
-----------------------------------
PWM_UH             driver UH
PWM_UL             driver UL
PWM_VH             driver VH
PWM_VL             driver VL
PWM_WH             driver WH
PWM_WL             driver WL

ADC_IU             U current shunt
ADC_IV             V current shunt
ADC_IW             W current shunt

FAULT              driver fault
ENABLE             driver enable
```

For stepper:

```text
PWM_AH
PWM_AL
PWM_BH
PWM_BL
ADC_IA
ADC_IB
```

Use the actual selected pins once the board configuration is established.

Do not leave wiring vague.

---

# 35. Engineering log

Record every important hardware discovery.

Examples:

```text
motor phase order
stepper winding pairs
ADC offsets
current scale
PWM polarity
dead time
motor current limit
phase resistance
pole-pair count
motor direction
contact threshold
holding current
gear ratio
finger dimensions
fault behavior
```

Do not leave this information only in chat.

---

# 36. Agent execution rules

You are expected to IMPLEMENT.

Do not stop after producing a plan.

Immediately:

1. inspect the repository
2. identify existing project structure
3. identify existing RA/FSP configuration
4. preserve established patterns
5. implement board bring-up
6. implement current sensing
7. implement the selected motor path
8. compile
9. resolve build errors
10. document required hardware wiring
11. continue to the next milestone

Do not switch language.

Do not replace the build system without necessity.

Do not create placeholder modules when real implementation is possible.

Do not claim hardware behavior has been validated unless it has actually been tested on hardware.

When hardware verification is not possible, finish all code that can be implemented statically and provide an exact test procedure.

---

# 37. Priority

Use this strict priority:

```text
WORKING CURRENT SENSING
        >
WORKING MOTOR DRIVE
        >
CURRENT CONTROL
        >
TORQUE CONTROL
        >
WORKING GRIPPER
        >
CONTACT DETECTION
        >
SAFE HOLD
        >
COMPLIANCE ESTIMATION
        >
SENSORLESS ADVANCED CONTROL
        >
UI / COSMETICS
```

Do not spend time on GUI work before the motor and gripper work.

---

# 38. Final technical story

The final demonstration should show:

```text
100 mΩ phase shunts
        |
        v
RA6T3 current acquisition
        |
        v
motor current / vector control
        |
        v
motor torque
        |
        v
single moving gripper finger
        |
        v
motor-load-based contact detection
        |
        v
controlled gripping torque
        |
        v
relative object compliance estimation
```

The main novelty is that the gripper obtains useful interaction information **without a load cell or tactile force sensor**.

The motor and current-control system act as both:

```text
ACTUATOR
+
SENSOR
```

The RA6T3 should therefore be presented as the core element that converts inexpensive electromechanical hardware into an adaptive robotic gripper.

---

# 39. Start now

Begin by inspecting the current workspace.

Then determine which hardware path is currently physically available:

```text
A. bipolar stepper + dual H-bridge

or

B. BLDC + 3-phase driver
```

Implement **current sensing first** using the available 100 mΩ shunts.

After current acquisition is verified, implement the simplest safe motor drive for the available motor.

Do not wait for the full final hardware set before implementing all code that can already be completed.
