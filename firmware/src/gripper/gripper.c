/**
 * @file gripper.c
 * @brief See gripper.h.
 *
 * Standstill load-angle tracking
 * ------------------------------
 * Back-EMF based estimates vanish when the rotor stops, so after the approach has frozen the field the gripper
 * tracks the load angle incrementally with the flux odometer (odometer.h): starting from the last dynamic
 * estimate, every rotor movement caused by a field step or a current change is measured as a flux-vector
 * displacement and added to or subtracted from the tracked angle. Loading is then done quasi-statically: the
 * field is advanced in small steps until the tracked load angle reaches the configured target, whatever the
 * object stiffness. The grip torque follows as Kt * I * sin(delta).
 */
#include <string.h>
#include "gripper/gripper.h"
#include "system/fault_manager.h"
#include "math/ag_math.h"
#include "motor/contact_trace.h"

#define FAST_RAMP        1.0e6f
#define LOAD_STEP_MIN_E  0.15f
#define LOAD_STEP_MAX_E  0.50f
#define LOAD_STEP_SOFT_E 1.20f     /* larger steps while the rotor keeps following (soft object) */
#define LOAD_STEPS_MAX   60u
#define LOAD_TOL_E       0.05f
#define DELTA_MAX_E      (AG_HALF_PI + 0.3f)

/* GRIP sub-phases */
enum
{
    GRIP_PHASE_LOAD_DECIDE = 0,
    GRIP_PHASE_LOAD_MOVE,
    GRIP_PHASE_LOAD_BIAS,
    GRIP_PHASE_RAMP,
    GRIP_PHASE_PROBE,
    GRIP_PHASE_DECIDE_HOLD,
    GRIP_PHASE_RELOAD_RELAX
};

/* ------------------------------------------------------------------------------------------------ helpers */

static void Gripper_Enter(gripper_t *g, gripper_state_t s, const char *msg)
{
    g->prev_state = g->state;
    g->state      = s;
    g->t_state    = 0.0f;
    g->phase      = 0u;
    g->t_phase    = 0.0f;
    if (msg != NULL)
    {
        g->status.message = msg;
    }
    if (s == GRIPPER_HOLD)
    {
        g->hold_relax_at_s = g->cfg->grip.hold_relax_s;
    }
}

static void Gripper_SetPhase(gripper_t *g, uint8_t phase)
{
    g->phase   = phase;
    g->t_phase = 0.0f;
}

float Gripper_FingerAngle(const gripper_t *g, float mech_angle)
{
    const ag_mechanics_cfg_t *m = &g->cfg->mechanics;
    float ratio = (m->motor_to_finger_ratio > 0.0f) ? m->motor_to_finger_ratio : 1.0f;
    return m->finger_zero_angle_rad + m->closing_direction * (mech_angle - g->home_mech) / ratio;
}

float Gripper_MechAngle(const gripper_t *g, float finger_angle)
{
    const ag_mechanics_cfg_t *m = &g->cfg->mechanics;
    float ratio = (m->motor_to_finger_ratio > 0.0f) ? m->motor_to_finger_ratio : 1.0f;
    return g->home_mech + m->closing_direction * (finger_angle - m->finger_zero_angle_rad) * ratio;
}

static float Gripper_ApproachSpeed(const gripper_t *g)
{
    float v = (g->user_speed_rad_s > 0.0f) ? g->user_speed_rad_s : g->cfg->grip.approach_speed_rad_s;
    return AG_Min(v, g->cfg->limits.max_speed_rad_s);
}

/** The fast-loop indicators are blind below the back-EMF speed floor and noisy while the drive accelerates; arm
 *  the reflex once the commanded speed has reached its target (well above the floor) and the estimator filters
 *  have settled, or, as a fallback, after the configured minimum close time. */
static bool Gripper_ReflexReady(const gripper_t *g, float target_speed)
{
    float w_cmd = AG_Abs(g->ms.velocity_cmd_rad_s);
    float w_e   = w_cmd * (float) g->cfg->motor.pole_pairs;
    bool  fast_enough = w_e >= 1.5f * g->cfg->motor.bemf_speed_floor_rad_s;
    bool  at_speed    = w_cmd >= 0.95f * AG_Abs(target_speed);
    bool  settled     = g->t_state >= 0.03f;
    /* The time limit is only for moves whose target speed can never be fast enough for the estimator. Where it
     * can, arming waits for the speed: on a mechanism with friction the rotor sticks and slips while the drive
     * accelerates, and a reflex armed by the clock in the middle of that took a slow moment for a contact
     * [vise, 2026-11-24: two stops 0.44 s into the move, at 12 of 20 rad/s]. */
    bool  can_be_fast = (AG_Abs(target_speed) * (float) g->cfg->motor.pole_pairs) >= 1.5f * g->cfg->motor.bemf_speed_floor_rad_s;
    return (fast_enough && at_speed && settled) ||
           (!can_be_fast && (g->t_state >= g->cfg->contact.minimum_close_time_ms * 1e-3f));
}

static float Gripper_GripTarget(const gripper_t *g)
{
    float a = (g->status.user_current_a > 0.0f) ? g->status.user_current_a : g->cfg->grip.grip_current_min_a;
    return AG_Clamp(a, 0.0f, g->cfg->grip.grip_current_max_a);
}

static bool Gripper_FingerAtLimit(const gripper_t *g)
{
    return Gripper_FingerAngle(g, g->ms.mech_angle_cmd_rad) >= g->cfg->mechanics.finger_max_angle_rad;
}

static void Gripper_CaptureContact(gripper_t *g)
{
    const motor_state_t *ms = &g->ms;
    float mech = ms->load.load_angle_valid ? ms->mech_angle_est_rad : ms->mech_angle_cmd_rad;
    g->status.contact_finger_angle_rad = Gripper_FingerAngle(g, mech);
    g->status.contact_current_a        = ms->current_target_a;
    g->status.contact_load_metric      = ms->load.load_metric;
    g->status.contact_torque_nm        = ms->load.torque_valid ? ms->load.estimated_torque_nm : 0.0f;
    g->status.contact_bemf_ratio       = ms->load.bemf_ratio;
    g->status.contact_load_angle_rad   = g->motor->load.delta_fast;
}

/** Measure the rotor motion since @p from (odometer) with the bias taken from the quiet interval bias_a..bias_b. */
static float Gripper_OdoMotion(const gripper_t *g, const odo_t *from, const odo_t *to, const odo_t *bias_a, const odo_t *bias_b)
{
    float bd, bq;
    bool sat;
    Odo_Bias(bias_a, bias_b, &bd, &bq);
    return Odo_DeltaE(from, to, bd, bq, g->cfg->motor.flux_linkage_wb, &sat);
}

static void Gripper_UpdateGripEstimates(gripper_t *g)
{
    const ag_config_t *cfg = g->cfg;
    g->status.load_angle_est_rad = g->delta_now;
    if (cfg->motor.kt_nm_per_a > 0.0f)
    {
        g->status.grip_torque_est_nm = cfg->motor.kt_nm_per_a * g->ms.current_target_a * sinf(AG_Clamp(g->delta_now, 0.0f, AG_HALF_PI));
    }
    else
    {
        g->status.grip_torque_est_nm = 0.0f;
    }
}

/* ------------------------------------------------------------------------------------------------ init / commands */

void Gripper_Init(gripper_t *g, ag_config_t *cfg, motor_t *motor, float dt)
{
    memset(g, 0, sizeof(*g));
    g->cfg   = cfg;
    g->motor = motor;
    g->dt    = dt;
    g->state = GRIPPER_DISABLED;
    g->prev_state = GRIPPER_DISABLED;
    Contact_Init(&g->contact, cfg, dt);
    Compliance_Init(&g->comp, cfg, dt);
    Adaptive_SlipInit(&g->slip, cfg, dt);
    g->status.object_class = AG_OBJECT_UNKNOWN;
    g->status.message = "boot";
    g->pending = GRIPPER_CMD_NONE;
    g->reload_sign = 1.0f;
    AG_LPF_Init(&g->friction_filter, 3.0f, dt);
}

bool Gripper_SensingBlind(const gripper_t *g, gripper_cmd_t cmd)
{
    /* The back-EMF estimates need a minimum electrical speed that grows with the current (Config_Derive). Below
     * it neither the load-angle path nor the stall path of the contact reflex has anything to go on, and the
     * field turns on over a stopped rotor until the move ends. On the screw vise tried first that hammered the
     * jaw into its end stop for seven seconds and wedged it harder than the motor could undo [bench 2026-11-24]. */
    const ag_config_t *cfg = g->cfg;
    if (cfg->grip.allow_blind_moves != 0.0f)
    {
        return false;
    }
    float speed = (cmd == GRIPPER_CMD_HOME) ? cfg->grip.homing_speed_rad_s : cfg->grip.approach_speed_rad_s;
    return (speed * (float) cfg->motor.pole_pairs) <= 1.05f * cfg->motor.bemf_speed_floor_rad_s;
}

bool Gripper_Command(gripper_t *g, gripper_cmd_t cmd)
{
    bool ok;
    if (((cmd == GRIPPER_CMD_CLOSE) || (cmd == GRIPPER_CMD_HOME)) && Gripper_SensingBlind(g, cmd))
    {
        g->status.message = "refused: contact sensing needs more speed at this current";
        return false;
    }
    switch (cmd)
    {
        case GRIPPER_CMD_ENABLE:      ok = (g->state == GRIPPER_DISABLED); break;
        case GRIPPER_CMD_DISABLE:     ok = true; break;
        case GRIPPER_CMD_CLEAR_FAULT: ok = (g->state == GRIPPER_FAULT); break;
        case GRIPPER_CMD_HOME:        ok = (g->state == GRIPPER_OPEN); break;
        case GRIPPER_CMD_CLOSE:       ok = (g->state == GRIPPER_OPEN); break;
        case GRIPPER_CMD_IDENT:       ok = (g->state == GRIPPER_OPEN) && !g->status.ident_running; break;
        case GRIPPER_CMD_HOLD:        ok = (g->state == GRIPPER_APPROACH) || (g->state == GRIPPER_HOLD); break;
        case GRIPPER_CMD_OPEN:
        case GRIPPER_CMD_RELEASE:
            ok = (g->state == GRIPPER_APPROACH) || (g->state == GRIPPER_CONTACT) || (g->state == GRIPPER_GRIP) ||
                 (g->state == GRIPPER_HOLD) || (g->state == GRIPPER_HOMING) || (g->state == GRIPPER_OPEN);
            break;
        default: ok = false; break;
    }
    if (ok)
    {
        g->pending = cmd;
    }
    return ok;
}

bool Gripper_SetCurrent(gripper_t *g, float amps)
{
    if ((amps < 0.0f) || (amps > g->cfg->grip.grip_current_max_a))
    {
        return false;
    }
    g->status.user_current_a = amps;
    if ((g->state == GRIPPER_HOLD) && (amps > 0.0f))
    {
        float old = g->status.hold_current_a;
        g->status.hold_current_a = amps;
        Motor_Hold(g->motor, amps, g->cfg->grip.grip_ramp_a_per_s);
        g->hold_relax_at_s = g->t_state + g->cfg->grip.hold_relax_s;      /* a new current gets its own time */
        /* The rotor relaxes toward (or away from) the field when the current changes: track it and re-load.
         * Not in the stop-and-hold mode: that mode exists because the quasi-static loading cannot be trusted on
         * the motor it is used with, so there the field stays frozen and only the current changes. (Without
         * this a `set_current` during a hold left HOLD for the re-load phases [bench 2026-11-22].) */
        if (!g->cfg->grip.hold_after_contact && (AG_Abs(amps - old) > 0.02f))
        {
            g->reload_sign      = (amps > old) ? 1.0f : -1.0f;
            g->reload_requested = true;
        }
    }
    return true;
}

bool Gripper_SetTorque(gripper_t *g, float torque_nm)
{
    float a = LoadEstimator_CurrentForTorque(g->cfg, torque_nm);
    if (a <= 0.0f)
    {
        return false;
    }
    return Gripper_SetCurrent(g, a);
}

bool Gripper_SetForce(gripper_t *g, float force_n)
{
    float t = LoadEstimator_TorqueForForce(g->cfg, force_n);
    if (t <= 0.0f)
    {
        return false;
    }
    return Gripper_SetTorque(g, t);
}

bool Gripper_RequestLearn(gripper_t *g)
{
    if ((g->state != GRIPPER_OPEN) || (g->cfg->grip.friction_map_enabled == 0.0f))
    {
        return false;
    }
    Motor_FrictionMapClear(g->motor);
    g->learn_requested = true;
    g->status.message  = "open: the next close learns the mechanism (jaws empty)";
    return true;
}

static void Gripper_StartRelease(gripper_t *g, const char *msg);

bool Gripper_Jog(gripper_t *g, float motor_rad)
{
    const ag_mechanics_cfg_t *mc = &g->cfg->mechanics;
    float range = (mc->finger_max_angle_rad - mc->finger_min_angle_rad) * mc->motor_to_finger_ratio;
    if ((g->state != GRIPPER_OPEN) || (AG_Abs(motor_rad) > 1.5f * range) || (motor_rad == 0.0f))
    {
        return false;
    }
    /* The opening move goes to home wherever that is, with the reflex armed: moving home and "releasing" to it
     * is the whole jog. What was learned along the old travel no longer lines up with the new one. */
    g->home_mech = g->ms.mech_angle_cmd_rad + mc->closing_direction * motor_rad;
    g->homed     = false;
    Motor_FrictionMapClear(g->motor);
    g->status.hold_current_a = g->ms.current_target_a;
    Gripper_StartRelease(g, "jog: moving home");
    return true;
}

bool Gripper_SetSpeed(gripper_t *g, float speed_rad_s)
{
    if ((speed_rad_s < 0.0f) || (speed_rad_s > g->cfg->limits.max_speed_rad_s))
    {
        return false;
    }
    g->user_speed_rad_s = speed_rad_s;
    return true;
}

/* ------------------------------------------------------------------------------------------------ transitions */

/* Learning pass of the friction map: called as the closing move starts. The bins cover the travel that is left. */
static void Gripper_BeginLearn(gripper_t *g)
{
    if (!g->learning)
    {
        return;
    }
    float dir    = g->cfg->mechanics.closing_direction;
    float travel = AG_Abs(Gripper_MechAngle(g, g->cfg->mechanics.finger_max_angle_rad) - g->ms.mech_angle_cmd_rad);
    Motor_FrictionMapBegin(g->motor, dir, travel);
}

static void Gripper_StartApproach(gripper_t *g)
{
    const ag_grip_cfg_t *gc = &g->cfg->grip;
    float dir = g->cfg->mechanics.closing_direction;
    Contact_Start(&g->contact, g->ms.mech_angle_cmd_rad);
    Motor_SetClosedLoopAllowed(g->motor, g->cfg->control.closed_loop_approach);
    Motor_SetStopOnContact(g->motor, false);   /* armed once the drive is up to speed (RunApproach) */
    /* Phase 0: bring the current up to the approach level with the field standing still; the move starts in
     * RunApproach once it is there. Starting both together left a mechanism with static friction behind:
     * on the screw vise tried first the rotor stuck for 0.15 s, broke loose, stuttered and was taken for a
     * contact at low speed [bench 2026-11-24]. */
    g->approach_from_a = g->ms.current_target_a;
    /* Friction map: a map learned at another current, speed or acceleration describes another move (the load
     * angle for the same friction changes with the current, and the acceleration is part of what it reads). */
    g->learning = false;
    if (gc->friction_map_enabled != 0.0f)
    {
        if (Motor_FrictionMapValid(g->motor) &&
            ((g->map_current_a != gc->approach_current_a) || (g->map_speed_rad_s != Gripper_ApproachSpeed(g)) ||
             (g->map_accel_rad_s2 != gc->approach_accel_rad_s2)))
        {
            Motor_FrictionMapClear(g->motor);
        }
        g->learning = !Motor_FrictionMapValid(g->motor) && ((gc->friction_map_auto_learn != 0.0f) || g->learn_requested);
    }
    g->learn_requested = false;
    if (gc->energise_before_move)
    {
        Motor_Hold(g->motor, gc->approach_current_a, gc->grip_ramp_a_per_s);
    }
    else
    {
        Motor_RunVelocity(g->motor, dir * Gripper_ApproachSpeed(g), gc->approach_accel_rad_s2, gc->approach_current_a);
        Gripper_BeginLearn(g);
    }
    g->status.no_object = false;
    g->status.object_class = AG_OBJECT_UNKNOWN;
    g->status.compliance.valid = false;
    g->probe_done = false;
    g->status.load_steps = 0u;
    AG_LPF_Reset(&g->friction_filter, 0.0f);
    g->friction_est_nm = 0.0f;
    Gripper_Enter(g, GRIPPER_APPROACH, g->learning ? "learning the mechanism (jaws must be empty)" : "approach");
}

static void Gripper_StartHoming(gripper_t *g)
{
    const ag_grip_cfg_t *gc = &g->cfg->grip;
    float dir = -g->cfg->mechanics.closing_direction;
    Contact_Start(&g->contact, g->ms.mech_angle_cmd_rad);
    Motor_SetClosedLoopAllowed(g->motor, false);
    Motor_SetStopOnContact(g->motor, false);
    Motor_RunVelocity(g->motor, dir * gc->homing_speed_rad_s, gc->approach_accel_rad_s2, gc->homing_current_a);
    Gripper_Enter(g, GRIPPER_HOMING, "homing");
}

static float Gripper_ReleaseCurrent(const gripper_t *g)
{
    return AG_Max(g->cfg->grip.approach_current_a, g->cfg->grip.release_current_a);
}

static void Gripper_StartRelease(gripper_t *g, const char *msg)
{
    Motor_SetClosedLoopAllowed(g->motor, false);
    Motor_SetStopOnContact(g->motor, false);
    Contact_Stop(&g->contact);
    /* Phase 0: bring the current to the level of the opening move before moving. */
    Motor_Hold(g->motor, Gripper_ReleaseCurrent(g), 2.0f * g->cfg->grip.grip_ramp_a_per_s);
    g->reload_requested = false;
    Gripper_Enter(g, GRIPPER_RELEASE, msg);
}

static void Gripper_EnterOpen(gripper_t *g, const char *msg)
{
    Motor_SetClosedLoopAllowed(g->motor, false);
    Motor_SetStopOnContact(g->motor, false);
    Contact_Stop(&g->contact);
    Motor_Hold(g->motor, g->cfg->grip.idle_current_a, g->cfg->grip.grip_ramp_a_per_s);
    Gripper_Enter(g, GRIPPER_OPEN, msg);
}

static void Gripper_EnterFault(gripper_t *g, const char *msg)
{
    Motor_Disable(g->motor);
    if (g->cfg->mechanics.session_home == 0.0f) { Motor_FrictionMapClear(g->motor); }
    Contact_Stop(&g->contact);
    g->enabling = false;
    Gripper_Enter(g, GRIPPER_FAULT, msg);
}

/**
 * Object compliance from the approach itself. Between the load angle leaving the free-running band (d0) and
 * reaching the stop target (d1) the field travelled latch_rise_travel_rad; the load angle growing from d0 to d1
 * accounts for (d1 - d0) / pole_pairs of that, the rest is the object giving way. The torque rose by
 * Kt * I * (sin d1 - sin d0) meanwhile, so travel / (I * (sin d1 - sin d0)) is Kt / k_object in mechanical rad
 * per amp: the same quantity the standstill probe reports, measured while the estimator is still valid.
 * A rigid object does not read zero: the estimator's lag adds field travel (speed x lag) to every reading.
 */
static void Gripper_DynamicCompliance(gripper_t *g, bool latched)
{
    ag_compliance_result_t r;
    memset(&r, 0, sizeof(r));
    r.object_class = AG_OBJECT_UNKNOWN;
    const motor_t *m = g->motor;
    float i  = g->cfg->grip.approach_current_a;
    float pp = (float) g->cfg->motor.pole_pairs;
    /* Only a contact the fast loop latched has a rise to read; anything else must not inherit the last one. */
    if (!latched)
    {
        g->status.compliance   = r;
        g->status.object_class = r.object_class;
        return;
    }
    if (m->latch_rise_valid && (i > 0.01f) && (pp > 0.0f))
    {
        float d0   = m->latch_rise_delta0;
        float d1   = m->latch_rise_delta1;
        /* With a friction map the torque that went into the object is what the load angle shows above the
         * learned level at each end (both bases are zero without a map). */
        float dsin = (sinf(d1) - sinf(m->latch_rise_base1)) - (sinf(d0) - sinf(m->latch_rise_base0));
        if (dsin > 0.05f)
        {
            float lead  = (d1 - d0) / pp;
            float moved = AG_Max(0.0f, m->latch_rise_travel_rad - lead);
            r.measured_compliance = m->latch_rise_travel_rad / (i * dsin);
            r.relative_compliance = moved / (i * dsin);
            r.field_stiffness     = 0.0f;
            r.valid               = true;
            r.object_class        = Compliance_Classify(g->cfg, r.relative_compliance, true);
        }
    }
    else if (m->latch_abrupt)
    {
        /* Stopped faster than the estimator can follow: no figure can be given, but the kind is not in doubt.
         * Reported as compliance 0 with the rise marked not valid, so the number is never mistaken for a
         * measurement. */
        r.measured_compliance = 0.0f;
        r.relative_compliance = 0.0f;
        r.valid               = false;
        r.object_class        = AG_OBJECT_RIGID;
    }
    g->status.compliance   = r;
    g->status.object_class = r.object_class;
}

static void Gripper_EnterContact(gripper_t *g)
{
    /* Whether the fast loop latched this contact must be read first: disarming the reflex clears the flag. */
    bool latched = Motor_ContactLatched(g->motor);
    /* Freeze the field immediately at the approach current; the rotor keeps its (dynamic) load angle. */
    Motor_SetClosedLoopAllowed(g->motor, false);
    Motor_SetStopOnContact(g->motor, false);
    Motor_Hold(g->motor, g->cfg->grip.approach_current_a, FAST_RAMP);
    g->loaded_current_a = g->cfg->grip.approach_current_a;
    Gripper_CaptureContact(g);
    /* Seed the standstill tracker with the dynamic estimate captured at the latch instant. The reflex fires when
     * that estimate crosses the target (or on a stall, where the true angle is between the target and 90
     * degrees), so the seed is bounded to that band: the estimate overshoots during the fast transient of an
     * impact. The odometer start is also taken at the latch instant (fast loop), not at this tick. */
    float target = g->cfg->grip.load_angle_target_rad;
    if (latched)
    {
        float seed = g->motor->latch_delta_valid ? AG_Abs(g->motor->latch_delta_fast) : target;
        g->delta_now = AG_Clamp(seed, target - 0.1f, AG_HALF_PI);
        g->odo0.d    = g->motor->latch_int_d;
        g->odo0.q    = g->motor->latch_int_q;
        g->odo0.abs  = g->motor->latch_int_abs;
        g->odo0.t_s  = g->t_now_s - (float) (AG_HAL_TimeUs() - g->motor->latch_time_us) * 1e-6f;
    }
    else
    {
        float seed = g->motor->load.delta_fast_valid ? AG_Abs(g->motor->load.delta_fast) : target;
        g->delta_now = AG_Clamp(seed, target - 0.1f, AG_HALF_PI);
        g->odo0 = Odo_Read(&g->ms, g->t_now_s);
    }
    if (g->cfg->grip.dynamic_compliance_enabled)
    {
        Gripper_DynamicCompliance(g, latched);
        if (latched)
        {
            /* Keep the reading with the recorded trace of this contact (read back by tools/contact_dump.py). */
            const motor_t *m = g->motor;
            ContactTrace_Result(m->latch_rise_valid, m->latch_rise_travel_rad, m->latch_rise_delta0,
                                m->latch_rise_delta1, g->status.compliance.measured_compliance,
                                g->status.compliance.relative_compliance, (uint8_t) g->status.object_class);
        }
    }
    Gripper_Enter(g, GRIPPER_CONTACT, "contact");
}

static void Gripper_EnterHold(gripper_t *g, float hold_a, const char *msg)
{
    g->status.hold_current_a = AG_Clamp(hold_a, 0.0f, g->cfg->grip.grip_current_max_a);
    Motor_Hold(g->motor, g->status.hold_current_a, g->cfg->grip.grip_ramp_a_per_s);
    Adaptive_SlipReset(&g->slip);
    g->status.slip_suspected = false;
    Gripper_Enter(g, GRIPPER_HOLD, msg);
}

/* ------------------------------------------------------------------------------------------------ command dispatch */

static void Gripper_ProcessCommand(gripper_t *g)
{
    gripper_cmd_t cmd = g->pending;
    g->pending = GRIPPER_CMD_NONE;
    if (cmd == GRIPPER_CMD_NONE)
    {
        return;
    }

    if (cmd == GRIPPER_CMD_DISABLE)
    {
        Motor_Disable(g->motor);
        if (g->cfg->mechanics.session_home == 0.0f) { Motor_FrictionMapClear(g->motor); }
        Contact_Stop(&g->contact);
        g->enabling = false;
        g->status.ident_running = false;
        Gripper_Enter(g, GRIPPER_DISABLED, "disabled");
        return;
    }

    switch (g->state)
    {
        case GRIPPER_DISABLED:
            if (cmd == GRIPPER_CMD_ENABLE)
            {
                if (Fault_Any() && (Fault_Get() & AG_FAULT_KILL_MASK))
                {
                    g->status.message = "clear faults first";
                    break;
                }
                Motor_Enable(g->motor);
                g->enabling = true;
                g->status.message = "enabling: offset calibration";
            }
            break;

        case GRIPPER_FAULT:
            if (cmd == GRIPPER_CMD_CLEAR_FAULT)
            {
                if (Fault_Clear())
                {
                    Gripper_Enter(g, GRIPPER_DISABLED, "faults cleared");
                }
                else
                {
                    g->status.message = "driver fault still present";
                }
            }
            break;

        case GRIPPER_OPEN:
            if (cmd == GRIPPER_CMD_CLOSE)       { Gripper_StartApproach(g); }
            else if (cmd == GRIPPER_CMD_HOME)   { Gripper_StartHoming(g); }
            else if (cmd == GRIPPER_CMD_IDENT)
            {
                Motor_StartIdent(g->motor, g->cfg->grip.homing_current_a);
                g->status.ident_running = true;
                g->status.message = "identification running";
            }
            else if ((cmd == GRIPPER_CMD_OPEN) || (cmd == GRIPPER_CMD_RELEASE))
            {
                if (g->homed)
                {
                    Motor_MoveTo(g->motor, Gripper_MechAngle(g, g->cfg->grip.open_angle_rad),
                                 g->cfg->grip.release_speed_rad_s, g->cfg->grip.approach_accel_rad_s2,
                                 g->cfg->grip.approach_current_a);
                }
            }
            break;

        case GRIPPER_HOMING:
            if ((cmd == GRIPPER_CMD_OPEN) || (cmd == GRIPPER_CMD_RELEASE))
            {
                Gripper_EnterOpen(g, "homing aborted");
            }
            break;

        case GRIPPER_APPROACH:
            if (cmd == GRIPPER_CMD_HOLD)
            {
                Gripper_EnterContact(g);
                g->status.message = "manual hold";
            }
            else if ((cmd == GRIPPER_CMD_OPEN) || (cmd == GRIPPER_CMD_RELEASE))
            {
                Gripper_StartRelease(g, "release");
            }
            break;

        case GRIPPER_CONTACT:
        case GRIPPER_GRIP:
        case GRIPPER_HOLD:
            if ((cmd == GRIPPER_CMD_OPEN) || (cmd == GRIPPER_CMD_RELEASE))
            {
                Gripper_StartRelease(g, "release");
            }
            else if ((cmd == GRIPPER_CMD_HOLD) && (g->state == GRIPPER_HOLD))
            {
                Motor_Hold(g->motor, g->status.hold_current_a, g->cfg->grip.grip_ramp_a_per_s);
            }
            break;

        default:
            break;
    }
}

/* ------------------------------------------------------------------------------------------------ state handlers */

static void Gripper_RunDisabled(gripper_t *g)
{
    if (!g->enabling)
    {
        return;
    }
    if (g->phase == 0u)
    {
        if (Motor_IsReady(g->motor))
        {
            Motor_Align(g->motor, g->cfg->control.align_current_a);
            Gripper_SetPhase(g, 1u);
            g->status.message = "aligning";
        }
        else if (!Motor_IsEnabled(g->motor))
        {
            g->enabling = false;
            Gripper_EnterFault(g, "offset calibration failed");
        }
    }
    else if (Motor_AlignDone(g->motor))
    {
        /* The rotor is pulled onto the field: define the relative home here. */
        g->enabling = false;
        if ((g->cfg->mechanics.session_home != 0.0f) && g->session_home_set)
        {
            /* A mechanism that holds the rotor while the stage is off: the reference still means the same
             * place, so home stays where the first enable after the reset put it, and the jaw goes back there
             * if the stage went off somewhere else (a fault in the middle of a grip). Taking the present
             * position as the new open end instead moved the working travel along the screw with every such
             * enable [bench 2026-11-24]. */
            if (AG_Abs(g->ms.mech_angle_cmd_rad - g->home_mech) > 0.05f)
            {
                g->status.hold_current_a = g->ms.current_target_a;
                Gripper_StartRelease(g, "enabled: returning to the home of this session");
            }
            else
            {
                Gripper_EnterOpen(g, "enabled (home of this session kept)");
            }
        }
        else
        {
            g->home_mech        = g->ms.mech_angle_cmd_rad;
            g->homed            = false;
            g->session_home_set = true;
            Motor_FrictionMapClear(g->motor);
            Gripper_EnterOpen(g, "enabled (not homed)");
        }
    }
}

static void Gripper_RunHoming(gripper_t *g)
{
    const ag_grip_cfg_t *gc = &g->cfg->grip;
    const ag_mechanics_cfg_t *mc = &g->cfg->mechanics;
    float dir = mc->closing_direction;

    switch (g->phase)
    {
        case 0u: /* moving toward the open stop */
        {
            float range = (mc->finger_max_angle_rad - mc->finger_min_angle_rad) * mc->motor_to_finger_ratio;
            if (!g->motor->stop_on_contact && Gripper_ReflexReady(g, gc->homing_speed_rad_s))
            {
                Motor_SetStopOnContact(g->motor, true);
            }
            bool slow_hit = Contact_Update(&g->contact, &g->ms);
            bool hit = Motor_ContactLatched(g->motor) || (slow_hit && !g->motor->stop_on_contact);
            if (hit)
            {
                Motor_SetStopOnContact(g->motor, false);
                Motor_Hold(g->motor, gc->homing_current_a, FAST_RAMP);
                Motor_SetMechAngle(g->motor, 0.0f);
                g->home_mech = 0.0f;
                Motor_TrustPosition(g->motor);
                g->homed = true;
                Gripper_SetPhase(g, 1u);
                g->status.message = "home stop found";
            }
            else if (g->contact.travel_rad > range * 1.2f)
            {
                Gripper_EnterOpen(g, "homing failed: no stop found");
                g->homed = false;
            }
            break;
        }
        case 1u: /* settle, then back off */
            if (g->t_phase >= gc->contact_settle_ms * 1e-3f)
            {
                Motor_MoveTo(g->motor, dir * gc->homing_backoff_rad, gc->homing_speed_rad_s,
                             gc->approach_accel_rad_s2, gc->homing_current_a);
                Gripper_SetPhase(g, 2u);
            }
            break;
        case 2u:
            if (Motor_TargetReached(g->motor))
            {
                Gripper_EnterOpen(g, "homed");
            }
            break;
        default:
            break;
    }
}

static void Gripper_RunApproach(gripper_t *g)
{
    float finger_cmd = Gripper_FingerAngle(g, g->ms.mech_angle_cmd_rad);

    if ((g->phase == 0u) && g->cfg->grip.energise_before_move)
    {
        const ag_grip_cfg_t *gc = &g->cfg->grip;
        float ramp_time = AG_Abs(gc->approach_current_a - g->approach_from_a) / AG_Max(gc->grip_ramp_a_per_s, 1e-3f);
        if (g->t_phase < ramp_time + 0.05f)
        {
            return;
        }
        Motor_RunVelocity(g->motor, g->cfg->mechanics.closing_direction * Gripper_ApproachSpeed(g),
                          gc->approach_accel_rad_s2, gc->approach_current_a);
        Gripper_BeginLearn(g);
        Gripper_SetPhase(g, 1u);
        g->t_state = 0.0f;              /* the timing of the approach counts from the start of the motion */
        return;
    }

    /* Arm the fast-loop reflex once the drive is up to speed. While it is armed the motor layer decides when
     * the object is loaded; the slow detector is only the fallback (closed loop / observer modes). */
    if (!g->motor->stop_on_contact && Gripper_ReflexReady(g, Gripper_ApproachSpeed(g)))
    {
        Motor_SetStopOnContact(g->motor, true);
    }
    /* Free-running load during the approach = friction + detent + acceleration: remembered for the compliance probe. */
    if (g->ms.load.load_angle_valid && (g->cfg->motor.kt_nm_per_a > 0.0f) && !Motor_ContactLatched(g->motor))
    {
        float t_free = g->cfg->motor.kt_nm_per_a * g->ms.current_target_a * AG_Max(0.0f, sinf(g->ms.load.load_angle_rad) * g->cfg->mechanics.closing_direction);
        g->friction_est_nm = AG_LPF_Update(&g->friction_filter, t_free);
    }

    bool slow_hit = Contact_Update(&g->contact, &g->ms);
    /* The slow detector stands in only where the fast reflex cannot work at all (closed loop, or a move too slow
     * for the estimator). While a move that will be fast enough is still getting up to speed, nothing is
     * judged: with friction in the mechanism the slow detector takes the running load for a contact [vise,
     * 2026-11-24: stop 0.79 s into the move, the instant before the reflex armed]. */
    bool reflex_will_arm = (Gripper_ApproachSpeed(g) * (float) g->cfg->motor.pole_pairs) >=
                           1.5f * g->cfg->motor.bemf_speed_floor_rad_s;
    bool hit = Motor_ContactLatched(g->motor) ||
               (slow_hit && (g->motor->in_closed_loop || (!g->motor->stop_on_contact && !reflex_will_arm)));
    if (hit)
    {
        if (g->learning)
        {
            /* Something was in the way: what was recorded is not the mechanism alone. A learning pass is not
             * a grip, so nothing is held and nothing is judged: the jaw goes back to where it started, and
             * the next close tries again. [bench 2026-11-24: it used to stop and hold like any contact, which
             * looked like a hold that never ends.] */
            (void) Motor_FrictionMapEnd(g->motor, false);
            g->learning = false;
            Motor_SetClosedLoopAllowed(g->motor, false);
            g->status.object_class     = AG_OBJECT_UNKNOWN;
            g->status.compliance.valid = false;
            g->status.hold_current_a   = g->cfg->grip.approach_current_a;
            Gripper_StartRelease(g, "learning pass stopped by a contact: nothing learned, opening");
            return;
        }
        Gripper_EnterContact(g);
        return;
    }
    if (finger_cmd >= g->cfg->mechanics.finger_max_angle_rad)
    {
        Motor_SetClosedLoopAllowed(g->motor, false);
        Motor_SetStopOnContact(g->motor, false);
        Motor_Hold(g->motor, g->cfg->grip.approach_current_a, FAST_RAMP);
        Contact_Stop(&g->contact);
        g->status.no_object = true;
        g->delta_now = 0.0f;
        if (g->learning)
        {
            /* The learning pass ran to the end with nothing in the way: keep it and open again by itself. */
            g->learning = false;
            bool learned = Motor_FrictionMapEnd(g->motor, true);
            if (learned)
            {
                g->map_current_a    = g->cfg->grip.approach_current_a;
                g->map_speed_rad_s  = Gripper_ApproachSpeed(g);
                g->map_accel_rad_s2 = g->cfg->grip.approach_accel_rad_s2;
            }
            g->status.hold_current_a = g->cfg->grip.approach_current_a;
            Gripper_StartRelease(g, learned ? "mechanism learned: opening" : "learning failed (estimate not usable): opening");
            return;
        }
        Gripper_EnterHold(g, g->cfg->grip.grip_current_min_a, "closed: no object detected");
        return;
    }
    if (finger_cmd > g->cfg->limits.max_finger_angle_rad)
    {
        Fault_Raise(AG_FAULT_FINGER_LIMIT);
        Gripper_EnterFault(g, "finger angle limit");
    }
}

/* CONTACT: the rotor relaxes after the freeze; measure that motion and correct the tracked load angle. */
static void Gripper_RunContact(gripper_t *g)
{
    float settle = g->cfg->grip.contact_settle_ms * 1e-3f;
    if (g->cfg->grip.hold_after_contact)
    {
        /* No standstill tracking: let the rotor settle against the object, then hold the frozen field. The hold
         * current follows the object class when adaptive hold is on, or the user's setting. */
        if (g->t_state >= settle)
        {
            float hold;
            if (g->status.user_current_a > 0.0f)       { hold = g->status.user_current_a; }
            else if (g->cfg->grip.adaptive_hold_enabled) { hold = Adaptive_HoldCurrent(g->cfg, g->status.object_class); }
            else                                         { hold = g->cfg->grip.grip_current_min_a; }
            g->probe_done = true;
            Gripper_EnterHold(g, hold, "holding");
        }
        return;
    }
    if ((g->phase == 0u) && (g->t_state >= 0.6f * settle))
    {
        g->odo1 = Odo_Read(&g->ms, g->t_now_s);
        Gripper_SetPhase(g, 1u);
    }
    else if ((g->phase == 1u) && (g->t_state >= settle))
    {
        odo_t odo2 = Odo_Read(&g->ms, g->t_now_s);
        float relax = Gripper_OdoMotion(g, &g->odo0, &g->odo1, &g->odo1, &odo2);
        g->delta_now = AG_Clamp(g->delta_now - relax, 0.0f, DELTA_MAX_E);
        g->grip_target_a = Gripper_GripTarget(g);
        g->last_step_followed = false;
        Gripper_Enter(g, GRIPPER_GRIP, "loading");
        g->phase = GRIP_PHASE_LOAD_DECIDE;
    }
}

static void Gripper_RunGrip(gripper_t *g)
{
    const ag_grip_cfg_t *gc = &g->cfg->grip;
    float half = 0.5f * gc->contact_settle_ms * 1e-3f;

    switch (g->phase)
    {
        case GRIP_PHASE_LOAD_DECIDE:
        {
            bool done = (g->delta_now >= gc->load_angle_target_rad - LOAD_TOL_E) ||
                        (g->status.load_steps >= LOAD_STEPS_MAX) || Gripper_FingerAtLimit(g) ||
                        (g->cfg->motor.flux_linkage_wb <= 0.0f);
            if (done)
            {
                Motor_Hold(g->motor, g->grip_target_a, gc->grip_ramp_a_per_s);
                g->loaded_current_a = g->grip_target_a;
                Gripper_SetPhase(g, GRIP_PHASE_RAMP);
                g->status.message = "grip ramp";
                break;
            }
            /* Quasi-static loading step: advance the field by a bounded amount and watch whether the rotor follows.
             * While the previous step was followed almost completely (object yielding) take bigger steps. */
            float max_step = g->last_step_followed ? LOAD_STEP_SOFT_E : LOAD_STEP_MAX_E;
            g->step_e = AG_Clamp(gc->load_angle_target_rad - g->delta_now, LOAD_STEP_MIN_E, max_step);
            float dir   = g->cfg->mechanics.closing_direction;
            float adv_m = g->step_e / (float) g->cfg->motor.pole_pairs;
            g->odo0 = Odo_Read(&g->ms, g->t_now_s);
            Motor_MoveTo(g->motor, g->ms.mech_angle_cmd_rad + dir * adv_m, gc->homing_speed_rad_s,
                         gc->approach_accel_rad_s2, g->ms.current_target_a);
            Gripper_SetPhase(g, GRIP_PHASE_LOAD_MOVE);
            break;
        }
        case GRIP_PHASE_LOAD_MOVE:
            if (Motor_TargetReached(g->motor) && (g->t_phase >= half))
            {
                g->odo1 = Odo_Read(&g->ms, g->t_now_s);
                Gripper_SetPhase(g, GRIP_PHASE_LOAD_BIAS);
            }
            break;

        case GRIP_PHASE_LOAD_BIAS:
            if (g->t_phase >= half)
            {
                odo_t odo2 = Odo_Read(&g->ms, g->t_now_s);
                float moved = Gripper_OdoMotion(g, &g->odo0, &g->odo1, &g->odo1, &odo2);
                /* A rotor that follows the step keeps its load angle; one that stays adds the step to it. */
                g->delta_now = AG_Clamp(g->delta_now + g->step_e - AG_Min(moved, g->step_e + 0.2f), 0.0f, DELTA_MAX_E);
                g->last_step_followed = (moved >= 0.8f * g->step_e);
                g->status.load_steps++;
                Gripper_SetPhase(g, GRIP_PHASE_LOAD_DECIDE);
            }
            break;

        case GRIP_PHASE_RAMP:
        {
            float ramp_time = AG_Abs(g->grip_target_a - g->ms.current_target_a) / AG_Max(gc->grip_ramp_a_per_s, 1e-3f);
            if (g->t_phase >= ramp_time + 0.05f)
            {
                /* One probe per grip. A re-load after the hold current was chosen comes through here again, and
                 * probing again would step the current, which asks for another re-load: HOLD and GRIP would
                 * alternate for ever (seen on the bench and, once tested for, in the simulation). */
                if (gc->compliance_probe_enabled && !g->probe_done &&
                    (g->grip_target_a + 0.5f * gc->compliance_probe_delta_a <= gc->grip_current_max_a) &&
                    (g->cfg->motor.flux_linkage_wb > 0.0f))
                {
                    g->probe_done = true;
                    g->probe_current_a = Compliance_Start(&g->comp, g->grip_target_a, g->delta_now, g->friction_est_nm);
                    Gripper_SetPhase(g, GRIP_PHASE_PROBE);
                    g->status.message = "compliance probe";
                }
                else
                {
                    Gripper_SetPhase(g, GRIP_PHASE_DECIDE_HOLD);
                }
            }
            break;
        }
        case GRIP_PHASE_PROBE:
            if (g->comp.step_requested)
            {
                Motor_Hold(g->motor, g->probe_current_a, FAST_RAMP);
                Compliance_StepApplied(&g->comp, &g->ms);
            }
            if (Compliance_Update(&g->comp, &g->ms))
            {
                g->status.compliance   = *Compliance_Result(&g->comp);
                g->status.object_class = g->status.compliance.object_class;
                /* The probe moved the rotor toward the field: the tracked load angle shrank by that much. */
                g->delta_now = AG_Clamp(g->delta_now - g->comp.delta_e_rad, 0.0f, DELTA_MAX_E);
                g->loaded_current_a = g->probe_current_a;
                Gripper_SetPhase(g, GRIP_PHASE_DECIDE_HOLD);
            }
            break;

        case GRIP_PHASE_DECIDE_HOLD:
        default:
        {
            float hold;
            if (g->status.user_current_a > 0.0f)
            {
                hold = g->status.user_current_a;
            }
            else if (gc->adaptive_hold_enabled)
            {
                hold = Adaptive_HoldCurrent(g->cfg, g->status.object_class);
            }
            else
            {
                hold = g->grip_target_a;
            }
            float i_now = g->ms.current_target_a;
            Gripper_EnterHold(g, hold, "holding");
            if (AG_Abs(g->status.hold_current_a - i_now) > 0.02f)
            {
                /* The current change relaxes the rotor; measure it and re-load to the target angle. */
                g->reload_sign      = (g->status.hold_current_a > i_now) ? 1.0f : -1.0f;
                g->reload_requested = true;
                g->status.message   = "holding (re-load pending: hold current differs from probe current)";
            }
            break;
        }

        case GRIP_PHASE_RELOAD_RELAX:
            if (g->t_phase >= half)
            {
                g->odo1 = Odo_Read(&g->ms, g->t_now_s);
                g->phase = GRIP_PHASE_RELOAD_RELAX + 1u;   /* second half: bias window */
                g->t_phase = 0.0f;
            }
            break;

        case GRIP_PHASE_RELOAD_RELAX + 1u:
            if (g->t_phase >= half)
            {
                odo_t odo2 = Odo_Read(&g->ms, g->t_now_s);
                float relax = Gripper_OdoMotion(g, &g->odo0, &g->odo1, &g->odo1, &odo2);
                g->delta_now = AG_Clamp(g->delta_now - g->reload_sign * relax, 0.0f, DELTA_MAX_E);
                g->grip_target_a = g->status.hold_current_a;
                g->status.load_steps = 0u;
                Gripper_SetPhase(g, GRIP_PHASE_LOAD_DECIDE);
                g->status.message = "re-loading at new current";
            }
            break;
    }
}

static void Gripper_RunHold(gripper_t *g)
{
    const ag_grip_cfg_t *gc = &g->cfg->grip;

    /* A hold that has stood for a while gives current back. Two reasons: a mechanism that holds by itself
     * (screw, worm) needs none once it has settled, and above its rated current the motor keeps warming for as
     * long as the grip lasts. The current is only ever taken down here, and the field is not moved. */
    if ((gc->hold_relax_s > 0.0f) && !g->reload_requested && (g->t_state >= g->hold_relax_at_s) &&
        (g->status.hold_current_a > gc->hold_relax_current_a + 1.0e-3f))
    {
        g->status.hold_current_a = gc->hold_relax_current_a;
        Motor_Hold(g->motor, g->status.hold_current_a, gc->grip_ramp_a_per_s);
        g->status.message = "holding (current reduced for a long hold)";
    }

    if (g->reload_requested)
    {
        /* Wait for the current ramp, then measure the relaxation and re-load (GRIP phases). */
        float ramp_time = AG_Abs(g->status.hold_current_a - g->loaded_current_a) / AG_Max(gc->grip_ramp_a_per_s, 1e-3f);
        if (g->t_state >= ramp_time + 0.02f)
        {
            g->reload_requested = false;
            g->odo0 = Odo_Read(&g->ms, g->t_now_s);
            Gripper_Enter(g, GRIPPER_GRIP, "re-load: measuring relaxation");
            g->phase = GRIP_PHASE_RELOAD_RELAX;
            return;
        }
    }

    if (Adaptive_SlipUpdate(&g->slip, &g->ms))
    {
        g->status.slip_events    = g->slip.events;
        g->status.slip_suspected = true;
        if (gc->adaptive_hold_enabled && (g->status.user_current_a <= 0.0f))
        {
            float old = g->status.hold_current_a;
            g->status.hold_current_a = Adaptive_SlipResponse(g->cfg, old);
            Motor_Hold(g->motor, g->status.hold_current_a, gc->grip_ramp_a_per_s);
            if (g->status.hold_current_a > old + 0.02f)
            {
                g->reload_sign      = 1.0f;
                g->reload_requested = true;
            }
            g->status.message = "slip suspected (experimental): hold current increased";
        }
    }
    if ((g->cfg->limits.max_grip_time_s > 0.0f) && (g->t_state > g->cfg->limits.max_grip_time_s))
    {
        Fault_Raise(AG_FAULT_GRIP_TIMEOUT);
        Gripper_StartRelease(g, "grip timeout: releasing");
    }
}

static void Gripper_RunRelease(gripper_t *g)
{
    const ag_grip_cfg_t *gc = &g->cfg->grip;
    switch (g->phase)
    {
        case 0u:
        {
            float ramp_time = AG_Abs(g->status.hold_current_a - Gripper_ReleaseCurrent(g)) / AG_Max(2.0f * gc->grip_ramp_a_per_s, 1e-3f);
            if (g->t_phase >= ramp_time + 0.02f)
            {
                float target = g->homed ? Gripper_MechAngle(g, gc->open_angle_rad) : g->home_mech;
                Motor_MoveTo(g->motor, target, gc->release_speed_rad_s, gc->approach_accel_rad_s2, Gripper_ReleaseCurrent(g));
                Motor_SetStopOnContact(g->motor, false);
                Gripper_SetPhase(g, 1u);
            }
            break;
        }
        case 1u:
        default:
            /* Arm the reflex so the finger never grinds into the open stop, or into anything else in its way,
             * if the position reference drifted. Same rule as the approach, including its time fallback: with
             * only the "fast enough for the back-EMF" clause a release slower than 1.5x the speed floor was
             * never protected, and a blocked return turned the field past a stalled rotor to the end of the
             * move (bench, 2026-11-22: 33 rad travelled of 180 commanded, nothing noticed). */
            if (!g->motor->stop_on_contact && (g->t_phase >= 0.03f) &&
                (AG_Abs(g->ms.velocity_cmd_rad_s) >= 0.95f * gc->release_speed_rad_s) &&
                ((AG_Abs(g->ms.velocity_cmd_rad_s) * (float) g->cfg->motor.pole_pairs >= 1.5f * g->cfg->motor.bemf_speed_floor_rad_s) ||
                 (g->t_phase >= g->cfg->contact.minimum_close_time_ms * 1e-3f)))
            {
                Motor_SetStopOnContact(g->motor, true);
            }
            if (Motor_ContactLatched(g->motor))
            {
                Motor_SetStopOnContact(g->motor, false);
                Motor_FrictionMapClear(g->motor);      /* the rotor is no longer where the reference says */
                Gripper_EnterOpen(g, "open (blocked while opening: stopped, home required)");
            }
            else if (Motor_TargetReached(g->motor))
            {
                Motor_SetStopOnContact(g->motor, false);
                Gripper_EnterOpen(g, g->ms.position_trusted ? "open" : "open (position untrusted: home required)");
            }
            break;
    }
}

/* ------------------------------------------------------------------------------------------------ tick */

void Gripper_Tick(gripper_t *g)
{
    Motor_Snapshot(g->motor, &g->ms);
    g->t_state += g->dt;
    g->t_phase += g->dt;
    g->t_now_s += g->dt;

    /* Kill-class faults take over everything. */
    uint32_t faults = Fault_Get();
    if ((faults & AG_FAULT_KILL_MASK) && (g->state != GRIPPER_FAULT))
    {
        Gripper_EnterFault(g, Fault_Name(faults & AG_FAULT_KILL_MASK));
    }
    /* Motor switched itself off (e.g. protective disable) while we believed it was running. */
    else if ((g->state != GRIPPER_DISABLED) && (g->state != GRIPPER_FAULT) && !Motor_IsEnabled(g->motor))
    {
        Gripper_EnterFault(g, "motor disabled unexpectedly");
    }

    Gripper_ProcessCommand(g);

    if (g->status.ident_running && Motor_IdentDone(g->motor))
    {
        g->status.ident_running = false;
        g->status.message = (g->motor->ident.state == IDENT_DONE) ? "identification done" : g->motor->ident.fail_reason;
        Motor_Hold(g->motor, g->cfg->grip.idle_current_a, g->cfg->grip.grip_ramp_a_per_s);
    }

    switch (g->state)
    {
        case GRIPPER_DISABLED: Gripper_RunDisabled(g); break;
        case GRIPPER_HOMING:   Gripper_RunHoming(g);   break;
        case GRIPPER_OPEN:     break;
        case GRIPPER_APPROACH: Gripper_RunApproach(g); break;
        case GRIPPER_CONTACT:  Gripper_RunContact(g);  break;
        case GRIPPER_GRIP:     Gripper_RunGrip(g);     break;
        case GRIPPER_HOLD:     Gripper_RunHold(g);     break;
        case GRIPPER_RELEASE:  Gripper_RunRelease(g);  break;
        case GRIPPER_FAULT:    break;
        default:               Gripper_EnterFault(g, "invalid state"); break;
    }

    /* Status for telemetry / commands. */
    g->status.state               = g->state;
    g->status.state_time_s        = g->t_state;
    g->status.homed               = g->homed;
    g->status.position_trusted    = g->ms.position_trusted;
    g->status.finger_angle_cmd_rad= Gripper_FingerAngle(g, g->ms.mech_angle_cmd_rad);
    g->status.finger_angle_est_rad= Gripper_FingerAngle(g, g->ms.mech_angle_est_rad);
    g->status.force               = LoadEstimator_Compute(g->cfg, &g->ms);
    g->status.faults              = Fault_Get();

    bool gripping = (g->state == GRIPPER_CONTACT) || (g->state == GRIPPER_GRIP) || (g->state == GRIPPER_HOLD);
    if (gripping)
    {
        Gripper_UpdateGripEstimates(g);
        /* At standstill the motor-level estimate is invalid; use the tracked load angle for the force estimate. */
        if (LoadEstimator_ForceMeaningful(g->cfg) && (g->cfg->motor.flux_linkage_wb > 0.0f))
        {
            const ag_mechanics_cfg_t *mc = &g->cfg->mechanics;
            float t_finger = g->status.grip_torque_est_nm * mc->motor_to_finger_ratio * mc->transmission_efficiency;
            g->status.force.estimated_force_n = t_finger / mc->effective_contact_radius_m;
            g->status.force.source = AG_FORCE_SOURCE_ESTIMATED;
        }
    }
    else
    {
        g->status.load_angle_est_rad = 0.0f;
        g->status.grip_torque_est_nm = 0.0f;
    }
}

const gripper_status_t *Gripper_Status(const gripper_t *g)        { return &g->status; }
const motor_state_t    *Gripper_MotorState(const gripper_t *g)    { return &g->ms; }

const char *Gripper_StateName(gripper_state_t s)
{
    switch (s)
    {
        case GRIPPER_DISABLED: return "DISABLED";
        case GRIPPER_HOMING:   return "HOMING";
        case GRIPPER_OPEN:     return "OPEN";
        case GRIPPER_APPROACH: return "APPROACH";
        case GRIPPER_CONTACT:  return "CONTACT";
        case GRIPPER_GRIP:     return "GRIP";
        case GRIPPER_HOLD:     return "HOLD";
        case GRIPPER_RELEASE:  return "RELEASE";
        case GRIPPER_FAULT:    return "FAULT";
        default:               return "?";
    }
}

const char *Gripper_CommandName(gripper_cmd_t c)
{
    switch (c)
    {
        case GRIPPER_CMD_ENABLE:      return "enable";
        case GRIPPER_CMD_DISABLE:     return "disable";
        case GRIPPER_CMD_HOME:        return "home";
        case GRIPPER_CMD_OPEN:        return "open";
        case GRIPPER_CMD_CLOSE:       return "close";
        case GRIPPER_CMD_HOLD:        return "hold";
        case GRIPPER_CMD_RELEASE:     return "release";
        case GRIPPER_CMD_CLEAR_FAULT: return "clear_fault";
        case GRIPPER_CMD_IDENT:       return "ident";
        default:                      return "none";
    }
}
