/**
 * @file config.c
 * @brief Bring-up defaults, derived values and validation for ag_config_t.
 *
 * READ BEFORE EDITING
 * -------------------
 * Values marked UNKNOWN are placeholders that make the firmware run safely at low current; they are NOT motor
 * data. Config_Validate() reports them through ag_unknown_t and the command interface prints them in `status`.
 * While AG_UNKNOWN_MOTOR_RL is set, the motor layer caps current at limits.unverified_current_cap_a and uses
 * conservative current-loop gains. The measurement procedures are in docs/bringup.md and the on-target
 * identification routine (motor_ident.c) fills R and L automatically.
 */
#include "system/config.h"
#include "hal/ag_hal.h"
#include "math/ag_math.h"

static void Config_CommonDefaults(ag_config_t *cfg)
{
    /* ---------------------------------------------------------------- current sense (brief section 5/6) */
    cfg->current_sense.shunt_resistance_ohm   = 0.100f;
    cfg->current_sense.shunt_power_rating_w   = 0.0f;   /* UNKNOWN: read the resistor rating, then set (e.g. 1.0 W). */
    cfg->current_sense.shunt_derating         = 0.5f;
    /* RA6T3 internal PGA, pseudo-differential mode: Vout = G*(AN - PGAVSS) + AVCC/2, G = 2.333 accepts +/-0.4 V,
     * i.e. +/-4 A through 100 mOhm straight into the ADC (~3.5 mA/LSB). Change both values if an external
     * amplifier is used instead (docs/hardware.md). */
    cfg->current_sense.amplifier_gain_v_per_v = 2.333f;
    cfg->current_sense.amplifier_offset_v     = 1.65f;
#ifdef AG_CFG_CSA_V_PER_A
    /* Build-time alternative: the power stage delivers amplified phase-current signals itself (e.g. the DRV8316
     * SOA/SOB/SOC outputs, biased at half its reference) and there is no shunt of ours in the path. The chain is
     * written as a 1 ohm "shunt" times the amplifier's volts per amp, so `amp_gain` reads in datasheet units.
     * The shunt rating stays 0: the dissipation check does not apply. */
    cfg->current_sense.shunt_resistance_ohm   = 1.0f;
    cfg->current_sense.amplifier_gain_v_per_v = AG_CFG_CSA_V_PER_A;
#endif
    cfg->current_sense.offset_cal_stage_on       = false;
    cfg->current_sense.offset_cal_settle_samples = 0u;
    cfg->current_sense.remove_common_mode        = false;
    cfg->current_sense.overcurrent_samples       = 1u;
#ifdef AG_CFG_CSA_V_PER_A
    /* Driver-integrated amplifiers sleep with the driver: wake it, wait 20 ms at 20 kHz, then average. */
    cfg->current_sense.offset_cal_stage_on       = true;
    cfg->current_sense.offset_cal_settle_samples = 400u;
    /* The zero sits at half the driver's own reference, which is not our ADC reference: accept +/-100 mV. */
    cfg->current_sense.offset_cal_tolerance_a    = 0.1f / (AG_CFG_CSA_V_PER_A);
    /* Seen with the DRV8316 on the bench: about once in tens of thousands of samples all three amplifier
     * outputs read ~0.2 V low for a single sample (-1.2 A on every phase at once, which no winding can do).
     * The common-mode part is removed, and the software trip waits for a second consecutive sample (100 us;
     * the driver's own over-current protection is the fast path). */
    cfg->current_sense.remove_common_mode        = true;
    cfg->current_sense.overcurrent_samples       = 2u;
#endif
    cfg->current_sense.adc_reference_v        = 3.3f;
    cfg->current_sense.adc_full_scale         = 4095u;
    cfg->current_sense.max_phase_current_a    = 1.5f;   /* software trip; the unverified-motor cap (0.3 A) rules until R/L are known. */
    cfg->current_sense.offset_cal_samples     = 512u;
    cfg->current_sense.offset_cal_tolerance_a = 0.15f;

    /* ---------------------------------------------------------------- mechanics (brief section 16) */
    cfg->mechanics.motor_to_finger_ratio       = 1.0f;   /* UNKNOWN until the transmission is built. */
    cfg->mechanics.closing_direction           = 1.0f;   /* verify on hardware: `close` must move toward the pad */
    cfg->mechanics.session_home                = 0.0f;   /* every enable takes the position it finds as home */
    cfg->mechanics.transmission_efficiency     = 1.0f;   /* UNKNOWN. 1.0 = direct drive. */
    cfg->mechanics.finger_length_m             = 0.050f; /* UNKNOWN. */
    cfg->mechanics.effective_contact_radius_m  = 0.050f; /* UNKNOWN. */
    cfg->mechanics.finger_zero_angle_rad       = 0.0f;
    cfg->mechanics.finger_min_angle_rad        = -0.05f; /* small margin behind the open stop */
    cfg->mechanics.finger_max_angle_rad        = 1.2f;   /* ~69 degrees of finger travel; adjust to the mechanism. */
    cfg->mechanics.backdrivable                = true;
    cfg->mechanics.geometry_verified           = false;

    /* ---------------------------------------------------------------- rates (brief section 20) */
    cfg->rates.pwm_frequency_hz     = 20000u;
    cfg->rates.current_loop_divider = 1u;      /* 20 kHz current loop */
    cfg->rates.motion_loop_hz       = 1000u;
    cfg->rates.gripper_loop_hz      = 250u;
    cfg->rates.telemetry_hz         = 20u;
    cfg->rates.dead_time_ns         = 500.0f;
    cfg->rates.min_low_side_on_ns   = 1500.0f; /* leaves room for ringing + ADC sample time */

    /* ---------------------------------------------------------------- limits (brief section 21) */
    cfg->limits.max_phase_current_a     = 1.5f;
    cfg->limits.max_rms_current_a       = 1.2f;   /* 0.144 W per 100 mOhm shunt */
    cfg->limits.max_iq_a                = 1.5f;
    cfg->limits.max_current_duration_s  = 5.0f;
    cfg->limits.max_shunt_voltage_v     = 0.4f;   /* 4 A through 100 mOhm; hardware comparator level */
    cfg->limits.max_torque_nm           = 0.0f;   /* 0 = not enforced until Kt is known */
    cfg->limits.max_duty                = 0.95f;
    cfg->limits.max_speed_rad_s         = 30.0f;  /* mechanical, ~290 rpm */
    cfg->limits.max_finger_angle_rad    = 1.25f;
    cfg->limits.max_grip_time_s         = 120.0f;
    cfg->limits.vbus_min_v              = 8.0f;
    cfg->limits.vbus_max_v              = 30.0f;
    cfg->limits.vbus_nominal_v          = 12.0f;
    cfg->limits.unverified_current_cap_a= 0.3f;

    /* ---------------------------------------------------------------- contact detection (brief section 13) */
    cfg->contact.minimum_closing_velocity = 0.2f;   /* rad/s mechanical */
    cfg->contact.load_threshold           = 0.6f;   /* 60 % of pull-out torque at the approach current */
    cfg->contact.torque_threshold_nm      = 0.0f;   /* used only when torque is valid */
    cfg->contact.bemf_ratio_threshold     = 0.5f;
    cfg->contact.contact_debounce_ms      = 20.0f;
    cfg->contact.minimum_close_time_ms    = 150.0f;
    cfg->contact.confidence_threshold     = 0.7f;

    /* ---------------------------------------------------------------- grip behaviour (sections 14, 17, 19, 23) */
    /* Grip currents are deliberately well above the detent/friction level of a small stepper (a NEMA17 at
     * 0.4 A vector current has only ~4x its detent torque available). The unverified-motor cap still applies. */
    cfg->grip.approach_speed_rad_s      = 3.0f;
    cfg->grip.approach_current_a        = 0.6f;
    cfg->grip.approach_accel_rad_s2     = 30.0f;
    cfg->grip.grip_current_min_a        = 0.6f;   /* = approach current: never unload the object after contact */
    cfg->grip.load_angle_target_rad     = 1.0f;   /* ~57 deg: loading target; leaves margin to pull-out for the estimate lag */
    cfg->grip.grip_current_max_a        = 1.2f;
    cfg->grip.grip_ramp_a_per_s         = 1.5f;
    cfg->grip.hold_current_soft_a       = 0.6f;
    cfg->grip.hold_current_medium_a     = 0.8f;
    cfg->grip.hold_current_rigid_a      = 1.0f;
    cfg->grip.hold_current_unknown_a    = 0.7f;
    cfg->grip.compliance_probe_delta_a  = 0.3f;   /* large step: pivot/transmission friction eats part of it */
    cfg->grip.compliance_probe_advance_speed_rad_s = 0.5f;
    /* C_rel = Kt / k_object (mech rad per A, object only). Foam ~0.2 Nm/rad -> ~0.8; a block ~60 Nm/rad -> ~0.003.
     * Friction biases the probe toward "stiffer", so the soft threshold is deliberately low. Tune on hardware. */
    cfg->grip.compliance_soft_threshold = 0.15f;
    cfg->grip.compliance_rigid_threshold= 0.03f;
    cfg->grip.homing_current_a          = 0.4f;
    cfg->grip.homing_speed_rad_s        = 2.5f;   /* must stay well above the back-EMF speed floor */
    cfg->grip.homing_backoff_rad        = 0.1f;
    cfg->grip.release_speed_rad_s       = 4.0f;
    cfg->grip.open_angle_rad            = 0.05f;
    cfg->grip.idle_current_a            = 0.15f;
    cfg->grip.contact_settle_ms         = 100.0f;  /* 60 % relaxation window, 40 % odometer bias window */
    cfg->grip.compliance_probe_window_ms= 80.0f;   /* motion settles in ~20 ms; a short window limits noise drift */
    cfg->grip.compliance_probe_blank_ms = 1.0f;
    cfg->grip.compliance_probe_enabled  = true;
    cfg->grip.adaptive_hold_enabled     = true;
    cfg->grip.hold_after_contact        = false;
    cfg->grip.dynamic_compliance_enabled= false;
    cfg->grip.rise_start_rad            = 0.4f;   /* well above the free-running load angle and its ripple */
    cfg->grip.friction_map_enabled      = 0.0f;
    cfg->grip.friction_map_auto_learn   = 0.0f;
    cfg->grip.contact_excess_rad        = 0.40f;
    cfg->grip.rise_excess_start_rad     = 0.15f;
    cfg->grip.rise_excess_drop_frac     = 0.5f;
    cfg->grip.rise_excess_lpf_hz        = 160.0f;   /* 1 ms */
    cfg->grip.energise_before_move      = false;
    cfg->grip.release_current_a         = 0.0f;
    cfg->grip.allow_blind_moves         = 0.0f;
    cfg->grip.hold_relax_s              = 0.0f;   /* off unless a profile or the user says otherwise */
    cfg->grip.hold_relax_current_a      = 0.0f;
    cfg->grip.slip_monitor_enabled      = false; /* experimental, off by default */
    cfg->grip.slip_bemf_threshold_v     = 0.05f;
    cfg->grip.slip_current_step_a       = 0.05f;

    /* ---------------------------------------------------------------- control */
    cfg->control.current_bandwidth_hz   = 500.0f;
    cfg->control.current_kp             = 0.0f;   /* derived */
    cfg->control.current_ki             = 0.0f;   /* derived */
    cfg->control.current_ff_decoupling  = 1.0f;
    /* Closed-loop speed PI (electrical rad/s error -> A). Gentle on purpose: the gripper only uses the closed
     * loop to observe load during the approach; its bandwidth must stay well below the observer PLL. */
    cfg->control.speed_kp               = 0.002f;
    cfg->control.speed_ki               = 0.02f;
    cfg->control.observer_gamma         = 0.0f;   /* derived from flux linkage when 0 */
    cfg->control.pll_bandwidth_hz       = 40.0f;
    cfg->control.sensorless_switch_speed_rad_s = 60.0f;  /* electrical */
    cfg->control.sensorless_switch_angle_tol_rad = 0.35f;
    cfg->control.sensorless_switch_time_ms = 100.0f;
    cfg->control.load_angle_filter_hz   = 50.0f;
    cfg->control.sync_damping_gain      = 300.0f;  /* ~0.2 damping ratio for a bare NEMA17 rotor at 0.5 A */
    cfg->control.contact_reflex_ms      = 6.0f;    /* stall path; the load-angle path counts 3x faster (2 ms) */
    cfg->control.align_current_a        = 0.3f;
    cfg->control.align_time_ms          = 300.0f;
    cfg->control.stepper_microsteps     = 64u;
    cfg->control.stepper_dq_control     = true;
    cfg->control.closed_loop_approach   = false;  /* observer runs as an estimator; speed loop stays open */
    cfg->control.observer_in_sync_drive = true;
}

void Config_LoadDefaults(ag_config_t *cfg, ag_motor_type_t motor_type)
{
    Config_CommonDefaults(cfg);
    cfg->motor_type    = motor_type;
    cfg->feedback_mode = AG_FEEDBACK_OPEN_LOOP;

    cfg->motor.params_verified = false;
    cfg->motor.rl_measured     = false;
    cfg->motor.flux_linkage_wb = 0.0f;   /* derived from Kt */

    if (motor_type == AG_MOTOR_TYPE_STEPPER_BIPOLAR)
    {
        /* Placeholders of the NEMA17 1.8 degree class, flagged UNKNOWN until measured (docs/bringup.md, `ident`). */
        cfg->motor.phase_resistance_ohm   = 2.0f;    /* UNKNOWN */
        cfg->motor.phase_inductance_h     = 3.0e-3f; /* UNKNOWN */
        cfg->motor.phase_inductance_q_h   = 3.0e-3f;
        cfg->motor.kt_nm_per_a            = 0.0f;    /* UNKNOWN: holding torque / rated current from the datasheet or test. */
        cfg->motor.pole_pairs             = 50u;     /* 1.8 degree hybrid stepper = 50 rotor teeth (verify: 200 steps/rev). */
        cfg->motor.rated_current_a        = 1.2f;    /* UNKNOWN: conservative (vector current, both phases) */
        cfg->motor.max_current_a          = 1.5f;
        cfg->motor.bemf_speed_floor_rad_s = 15.0f;   /* electrical rad/s; refined by Config_Derive when Kt is known. */
        cfg->motor.bemf_speed_floor_base_rad_s = 15.0f;
        cfg->motor.resistance_uncertainty      = 0.1f;

        cfg->current_sense.topology      = AG_SENSE_INLINE_BIDIRECTIONAL;
        cfg->current_sense.channel_count = 2u;
        cfg->control.stepper_dq_control  = true;
    }
    else
    {
        /* Placeholders of a small 12-24 V gimbal/BLDC class, flagged UNKNOWN until measured. */
        cfg->motor.phase_resistance_ohm   = 1.0f;    /* UNKNOWN */
        cfg->motor.phase_inductance_h     = 1.0e-3f; /* UNKNOWN */
        cfg->motor.phase_inductance_q_h   = 1.0e-3f; /* UNKNOWN */
        cfg->motor.kt_nm_per_a            = 0.0f;    /* UNKNOWN (Kt = 60/(2*pi*Kv*sqrt3)... see docs/bringup.md) */
        cfg->motor.pole_pairs             = 7u;      /* UNKNOWN: count magnets / 2 */
        cfg->motor.rated_current_a        = 1.0f;    /* UNKNOWN */
        cfg->motor.max_current_a          = 1.5f;
        cfg->motor.bemf_speed_floor_rad_s = 15.0f;   /* electrical rad/s; raised by Config_Derive when Kt is known */
        cfg->motor.bemf_speed_floor_base_rad_s = 15.0f;
        cfg->motor.resistance_uncertainty      = 0.1f;

        cfg->current_sense.topology      = AG_SENSE_LOW_SIDE_PER_LEG;
        cfg->current_sense.channel_count = 3u;
        /* Few pole pairs -> low electrical speed: approach faster and hand over to the observer earlier. The
         * synchronising stiffness is lower too, so the I/f damping gain is scaled down. */
        cfg->grip.approach_speed_rad_s   = 8.0f;
        cfg->control.sensorless_switch_speed_rad_s = 30.0f;
        cfg->control.sync_damping_gain   = 60.0f;

#ifdef AG_CFG_MOTOR_PROFILE_2804
        /* 2804 hollow-shaft gimbal motor with AS5600 (DFRobot FIT1034 class), datasheet values, NOT measured:
         * 12N14P -> 7 pole pairs, "phase resistance" 2.3 ohm, "phase inductance" 0.86 mH, flux 0.0035 Wb, 220 KV,
         * rated 0.4 A, maximum 1 A, about 0.03 Nm. Kt per amp of iq = 1.5 * p * flux = 0.0368 Nm/A, which agrees
         * with (sqrt(3)/2) * 60 / (2 pi KV) = 0.0376. `ident` replaces R and L; params_verified stays false, so
         * the 0.3 A cap rules until `verify_motor`. Every current below respects the 1 A maximum.
         *
         * Speeds: lambda * w_e must clear the resistive error (Config_Derive: w_e > 3 * 0.1 * R * I / lambda =
         * 100 rad/s electrical = 14 rad/s mechanical at 0.3 A with the measured 3.9 ohm), hence much faster
         * approach and homing than the generic defaults. Motor-side speeds this high only make sense behind a
         * reduction; all of this is provisional until the mechanism exists. */
        /* R and L as `ident` measured them on the bench through the DRV8316 (2026-11-22): 3.91 ohm, 1.08 mH.
         * That resistance is what the controller sees, driver losses and dead time included; the datasheet
         * says 2.3 ohm / 0.86 mH for the winding alone. */
        cfg->motor.phase_resistance_ohm   = 3.9f;
        cfg->motor.phase_inductance_h     = 1.08e-3f;
        cfg->motor.phase_inductance_q_h   = 1.08e-3f;
        /* Those two are measurements, so they count as measured from power-up (user decision 2026-11-22).
         * Otherwise a board started from its button alone, with no `ident`, stays under the 0.3 A cap for
         * unknown motors and holds every object at 0.3 A whatever its class. `ident` still replaces them. */
        cfg->motor.rl_measured            = true;
        /* The closed loop is not used with this motor, and the current-loop interrupt has no time to spare
         * on the RA6T3 (37.5 us of 50 with the observer, stage idle, at -O2 [bench 2026-11-24]). */
        cfg->control.observer_in_sync_drive = false;
        /* ...and known to better than the generic 10 %: voltage against current at standstill is a straight
         * line of 3.93 ohm with 36 mV of offset (2026-11-22), and nine minutes at 0.5 A add 5 to 7 %. With 5 %
         * the estimator works from 100 rad/s electrical at 0.6 A instead of 200, which a mechanism with
         * friction needs: the screw vise tried first took 0.5 to 0.6 A to move at all (2026-11-24). */
        cfg->motor.resistance_uncertainty = 0.05f;
        cfg->motor.kt_nm_per_a            = 0.0368f;
        cfg->motor.pole_pairs             = 7u;
        cfg->motor.rated_current_a        = 0.4f;
        cfg->motor.max_current_a          = 1.0f;

        cfg->limits.max_phase_current_a   = 1.0f;
        cfg->limits.max_iq_a              = 1.0f;
        cfg->limits.max_rms_current_a     = 0.8f;   /* ceiling for short grips; rated continuous is 0.4 A */
        /* A grip may be held for ten minutes before the firmware gives up with a fault and releases (the
         * generic two minutes end a demonstration in mid-sentence; user decision 2026-11-22). The hold currents
         * are 0.3 to 0.5 A against 0.4 A rated continuous and 1 A maximum. On a screw, which holds by itself,
         * cutting the current after a few seconds would be the better answer. */
        cfg->limits.max_grip_time_s       = 600.0f;
        /* ...and after half a minute a hold comes down to the rated current. Measured 2026-11-22: 0.5 A warms
         * the winding by 13 to 18 K in nine minutes, 0.8 A would settle 45 to 65 K up. */
        cfg->grip.energise_before_move    = true;
        cfg->grip.hold_relax_s            = 30.0f;
        cfg->grip.hold_relax_current_a    = 0.4f;
        cfg->current_sense.max_phase_current_a = 1.0f;

        cfg->grip.approach_speed_rad_s    = 20.0f;
        cfg->grip.approach_current_a      = 0.30f;
        cfg->grip.grip_current_min_a      = 0.30f;
        cfg->grip.grip_current_max_a      = 0.80f;
        cfg->grip.hold_current_soft_a     = 0.30f;
        cfg->grip.hold_current_medium_a   = 0.40f;
        cfg->grip.hold_current_rigid_a    = 0.50f;
        cfg->grip.hold_current_unknown_a  = 0.35f;
        cfg->grip.compliance_probe_delta_a= 0.15f;
        cfg->grip.homing_current_a        = 0.25f;
        cfg->grip.homing_speed_rad_s      = 16.0f;
        cfg->grip.release_speed_rad_s     = 20.0f;
        cfg->grip.idle_current_a          = 0.10f;
        cfg->control.align_current_a      = 0.25f;
        /* Bench finding 2026-11-22: with 3.5 mWb of flux the standstill tracker is fooled by the driver's
         * voltage error (field stepped nine electrical turns past a rotor held still). So: stop on contact,
         * hold, and judge the object from the load rise during the approach. Thresholds are in motor rad of
         * object travel per amp and are placeholders until measured on the mechanism. */
        cfg->grip.hold_after_contact         = true;
        cfg->grip.compliance_probe_enabled   = false;
        cfg->grip.dynamic_compliance_enabled = true;
        cfg->grip.compliance_soft_threshold  = 10.0f;
        cfg->grip.compliance_rigid_threshold = 3.0f;
#endif
    }

    /* The mechanism, when the build names it (parameters are not stored, so a board that has to work from its
     * button alone after power-up needs them compiled in). AG_CFG_MECH_RATIO: plain motor-to-finger ratio, also
     * used as a "virtual reduction" on a bare motor. AG_CFG_MECH_FINGER30: the printed finger. */
#ifdef AG_CFG_MECH_RATIO
    cfg->mechanics.motor_to_finger_ratio = (float) (AG_CFG_MECH_RATIO);
#endif
#ifdef AG_CFG_MECH_FINGER30
    /* mechanism/finger (designed 2026-11-24): 12:60 and 12:72 spur gears, pad 48 mm from the pivot, 69 degrees
     * between the open-stop post and the wall. 80 % is a guess for two printed stages. The approach
     * accelerates fast enough to be at speed after 4 degrees of finger travel, because the whole swing is only
     * 36 rad at the motor. On the assembled mechanism the finger closes with negative motor rotation (seen
     * 2026-11-25 with the phases wired as on the bench: "close" swung it to the open stop). */
    Config_SetGearedFinger(cfg, 30.0f, 0.048f, 1.204f, 0.8f);
    cfg->grip.approach_accel_rad_s2  = 100.0f;
    cfg->mechanics.closing_direction = -1.0f;
    /* First runs, 2026-11-25. The wall is met 35.4 to 36.0 rad from the post, exactly where the swing ends, so
     * an empty close was "no object" or a contact with the wall by chance: the travel now ends 34 rad from
     * the post, and closing on nothing always says so (nothing thinner than 3 mm is gripped).
     * Class limits from two labelled runs with a solid block and a sponge: the block reads 7.3 to 10.0 rad/A
     * (the printed mechanism gives about 2 mm at the pad by itself), the sponge 12.6 to 19.9 when it is set
     * against the wall. The band between them is narrow; a reading inside it gets no verdict. */
    cfg->mechanics.finger_max_angle_rad  = 34.0f / 30.0f;
    cfg->grip.compliance_rigid_threshold = 11.0f;
    cfg->grip.compliance_soft_threshold  = 11.5f;
    /* Later the same day: those limits did not hold. Traces at 2.5 kHz show the fast estimate at 0.35 to 0.55 rad
     * while the gears run free, rippling by 0.1 rad, so the fixed start of the window (0.41) lies inside it and
     * the window restarted on every dip: a block read 3 to 9 rad/A, a sponge 8 to 18. So the finger uses the
     * friction map as well: the first close after an enable learns the free-running level, the window starts
     * 0.15 rad above it on a 3 ms average and is dropped only when that average is back on the level, and the
     * stop comes 0.6 rad above it (about the 1.0 rad it was, which stays in force). The gears do not hold the
     * finger with the stage off, so every enable is a new home and a new map. Readings taken this way, first
     * run on the mechanism the same day: block 12.0 to 13.9 rad/A (four grips), sponge 21.3 to 40.2 (seven);
     * two grips of an object that was not noted read 17. The learned level runs from -0.05 to 0.33 rad along
     * the travel. Labelled run with two rigid and two soft blocks, three grips each, the same day: rigid 5.3 to
     * 13.4, soft 16.8 to 41.1, two of the six soft grips below 19. Largest rigid reading in all runs 14.7. So
     * the soft limit is 16, and only 15 to 16 is left without a verdict. */
    cfg->grip.friction_map_enabled       = 1.0f;
    cfg->grip.friction_map_auto_learn    = 1.0f;
    cfg->grip.contact_excess_rad         = 0.60f;
    cfg->grip.rise_excess_start_rad      = 0.15f;
    cfg->grip.rise_excess_drop_frac      = 1.0f;
    cfg->grip.rise_excess_lpf_hz         = 50.0f;
    cfg->grip.compliance_rigid_threshold = 15.0f;
    cfg->grip.compliance_soft_threshold  = 16.0f;
#endif
#ifdef AG_CFG_MECH_CLOSING_DIR
    cfg->mechanics.closing_direction = ((float) (AG_CFG_MECH_CLOSING_DIR) < 0.0f) ? -1.0f : 1.0f;
#endif

    Config_Derive(cfg);
}

void Config_SetGearedFinger(ag_config_t *cfg, float ratio, float pad_radius_m, float swing_rad, float efficiency)
{
    ag_mechanics_cfg_t *mc = &cfg->mechanics;
    if ((ratio < 1.0f) || (pad_radius_m <= 0.0f) || (swing_rad <= 0.0f))
    {
        return;
    }
    mc->motor_to_finger_ratio      = ratio;
    mc->finger_length_m            = pad_radius_m;
    mc->effective_contact_radius_m = pad_radius_m;
    mc->finger_zero_angle_rad      = 0.0f;
    mc->finger_max_angle_rad       = swing_rad;
    mc->backdrivable               = true;
    cfg->limits.max_finger_angle_rad = swing_rad + 0.05f;
    if (efficiency > 0.0f)
    {
        mc->transmission_efficiency = AG_Clamp(efficiency, 0.05f, 1.0f);
    }
}

float Config_ShuntCurrentLimitA(const ag_current_sense_cfg_t *cs)
{
    if ((cs->shunt_power_rating_w <= 0.0f) || (cs->shunt_resistance_ohm <= 0.0f))
    {
        return 0.0f;
    }
    float derate = (cs->shunt_derating <= 0.0f) ? 1.0f : cs->shunt_derating;
    return sqrtf(cs->shunt_power_rating_w * derate / cs->shunt_resistance_ohm);
}

void Config_Derive(ag_config_t *cfg)
{
    /* Flux linkage from Kt.
     *   BLDC (3-phase, amplitude-invariant dq):   T = 1.5 * p * lambda * iq       -> lambda = Kt / (1.5 p)
     *   Stepper (2-phase, currents are alpha/beta): T = N_r * lambda * I * sin(delta) -> lambda = Kt / N_r
     */
    if ((cfg->motor.flux_linkage_wb <= 0.0f) && (cfg->motor.kt_nm_per_a > 0.0f) && (cfg->motor.pole_pairs > 0u))
    {
        if (cfg->motor_type == AG_MOTOR_TYPE_BLDC)
        {
            cfg->motor.flux_linkage_wb = cfg->motor.kt_nm_per_a / (1.5f * (float) cfg->motor.pole_pairs);
        }
        else
        {
            cfg->motor.flux_linkage_wb = cfg->motor.kt_nm_per_a / (float) cfg->motor.pole_pairs;
        }
    }

    /* Back-EMF speed floor: where lambda*omega_e equals roughly 3x the resistive voltage uncertainty (10 % of R*I). */
    if ((cfg->motor.flux_linkage_wb > 0.0f) && (cfg->motor.phase_resistance_ohm > 0.0f))
    {
        /* Recomputed from the base every time: it used to be raised only, so one `set approach_i` to a high
         * value left the estimator switched off at the normal speed for the rest of the session. */
        float v_err  = cfg->motor.resistance_uncertainty * cfg->motor.phase_resistance_ohm * cfg->grip.approach_current_a;
        float w_min  = 3.0f * v_err / cfg->motor.flux_linkage_wb;
        cfg->motor.bemf_speed_floor_rad_s = AG_Max(cfg->motor.bemf_speed_floor_base_rad_s, w_min);
    }

    /* Current loop PI from R/L: plant 1/(Ls+R); PI zero at R/L gives first-order closed loop with bandwidth w. */
    if ((cfg->control.current_kp <= 0.0f) || (cfg->control.current_ki <= 0.0f))
    {
        float w = AG_TWO_PI * cfg->control.current_bandwidth_hz;
        cfg->control.current_kp = cfg->motor.phase_inductance_h * w;
        cfg->control.current_ki = cfg->motor.phase_resistance_ohm * w;
    }

    /* Observer gain: Ortega observer gamma scaled to flux^2 so that convergence rate is ~ gamma*lambda^2. */
    if ((cfg->control.observer_gamma <= 0.0f) && (cfg->motor.flux_linkage_wb > 0.0f))
    {
        cfg->control.observer_gamma = 1000.0f / (cfg->motor.flux_linkage_wb * cfg->motor.flux_linkage_wb);
    }

    /* Shunt-derived limits: never exceed what the resistor can dissipate. */
    float shunt_limit = Config_ShuntCurrentLimitA(&cfg->current_sense);
    if (shunt_limit > 0.0f)
    {
        if (cfg->limits.max_rms_current_a > shunt_limit)
        {
            cfg->limits.max_rms_current_a = shunt_limit;
        }
    }
    /* Software trip is the lowest of: configured, motor peak, ADC full-scale minus margin. */
    if (cfg->current_sense.max_phase_current_a > cfg->motor.max_current_a)
    {
        cfg->current_sense.max_phase_current_a = cfg->motor.max_current_a;
    }
    if (cfg->limits.max_phase_current_a > cfg->current_sense.max_phase_current_a)
    {
        cfg->limits.max_phase_current_a = cfg->current_sense.max_phase_current_a;
    }
    if (cfg->limits.max_iq_a > cfg->limits.max_phase_current_a)
    {
        cfg->limits.max_iq_a = cfg->limits.max_phase_current_a;
    }
    if (cfg->grip.grip_current_max_a > cfg->limits.max_rms_current_a)
    {
        cfg->grip.grip_current_max_a = cfg->limits.max_rms_current_a;
    }
    if (cfg->mechanics.effective_contact_radius_m <= 0.0f)
    {
        cfg->mechanics.effective_contact_radius_m = cfg->mechanics.finger_length_m;
    }
}

uint32_t Config_Validate(const ag_config_t *cfg, uint32_t *unknowns)
{
    uint32_t faults = 0u;
    uint32_t unk    = 0u;

    if (cfg->current_sense.shunt_resistance_ohm <= 0.0f) { faults |= AG_FAULT_CONFIG; }
    if (cfg->current_sense.adc_reference_v <= 0.0f)      { faults |= AG_FAULT_CONFIG; }
    if (cfg->current_sense.adc_full_scale < 255u)        { faults |= AG_FAULT_CONFIG; }
    if (cfg->current_sense.channel_count == 0u || cfg->current_sense.channel_count > AG_HAL_MAX_SENSE_CHANNELS)
    {
        faults |= AG_FAULT_CONFIG;
    }
    if (cfg->rates.pwm_frequency_hz < 4000u || cfg->rates.pwm_frequency_hz > 50000u) { faults |= AG_FAULT_CONFIG; }
    if (cfg->rates.current_loop_divider == 0u)      { faults |= AG_FAULT_CONFIG; }
    if (cfg->limits.max_duty <= 0.5f || cfg->limits.max_duty > 1.0f) { faults |= AG_FAULT_CONFIG; }
    if (cfg->motor.pole_pairs == 0u)                { faults |= AG_FAULT_CONFIG; }
    if (cfg->motor.phase_inductance_h <= 0.0f || cfg->motor.phase_resistance_ohm <= 0.0f) { faults |= AG_FAULT_CONFIG; }
    if (cfg->grip.approach_current_a > cfg->limits.max_phase_current_a) { faults |= AG_FAULT_CONFIG; }
    if (cfg->grip.grip_current_max_a > cfg->limits.max_phase_current_a) { faults |= AG_FAULT_CONFIG; }
    if (cfg->mechanics.finger_max_angle_rad <= cfg->mechanics.finger_min_angle_rad) { faults |= AG_FAULT_CONFIG; }

    if (cfg->current_sense.shunt_power_rating_w <= 0.0f) { unk |= AG_UNKNOWN_SHUNT_RATING; }
    if (!cfg->motor.params_verified && !cfg->motor.rl_measured) { unk |= AG_UNKNOWN_MOTOR_RL; }
    if (cfg->motor.kt_nm_per_a <= 0.0f)                  { unk |= AG_UNKNOWN_MOTOR_KT; }
    if (!cfg->motor.params_verified)                     { unk |= AG_UNKNOWN_POLE_PAIRS; }
    if (!cfg->mechanics.geometry_verified)               { unk |= AG_UNKNOWN_GEAR_RATIO | AG_UNKNOWN_FINGER_GEOMETRY; }
    if (cfg->current_sense.amplifier_gain_v_per_v <= 0.0f) { unk |= AG_UNKNOWN_AMPLIFIER_GAIN; }

    /* Power check: the configured maximum current against the shunt rating when known. */
    float shunt_limit = Config_ShuntCurrentLimitA(&cfg->current_sense);
    if ((shunt_limit > 0.0f) && (cfg->limits.max_rms_current_a > shunt_limit * 1.01f))
    {
        faults |= AG_FAULT_CONFIG;
    }

    if (unknowns != NULL)
    {
        *unknowns = unk;
    }
    return faults;
}

const char *Config_MotorTypeName(ag_motor_type_t t)
{
    return (t == AG_MOTOR_TYPE_BLDC) ? "bldc" : "stepper";
}

const char *Config_UnknownName(ag_unknown_t u)
{
    switch (u)
    {
        case AG_UNKNOWN_SHUNT_RATING:    return "shunt_power_rating";
        case AG_UNKNOWN_MOTOR_RL:        return "motor_R_L";
        case AG_UNKNOWN_MOTOR_KT:        return "motor_Kt";
        case AG_UNKNOWN_POLE_PAIRS:      return "pole_pairs";
        case AG_UNKNOWN_GEAR_RATIO:      return "gear_ratio";
        case AG_UNKNOWN_FINGER_GEOMETRY: return "finger_geometry";
        case AG_UNKNOWN_AMPLIFIER_GAIN:  return "amplifier_gain";
        default:                         return "none";
    }
}
