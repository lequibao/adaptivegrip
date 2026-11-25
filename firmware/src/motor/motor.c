/**
 * @file motor.c
 * @brief See motor.h.
 */
#include <string.h>
#include "motor/motor.h"
#include "system/fault_manager.h"
#include "math/ag_math.h"
#include "motor/contact_trace.h"

/* ------------------------------------------------------------------------------------------------ helpers */

static void Motor_HandBackToSync(motor_t *m);

static float Motor_ComputeCap(const motor_t *m)
{
    const ag_config_t *cfg = m->cfg;
    float cap = cfg->limits.max_phase_current_a;
    cap = AG_Min(cap, cfg->current_sense.max_phase_current_a);
    cap = AG_Min(cap, cfg->motor.max_current_a);
    float shunt = Config_ShuntCurrentLimitA(&cfg->current_sense);
    if (shunt > 0.0f)
    {
        cap = AG_Min(cap, shunt * 1.41f); /* peak of a sinusoid whose RMS equals the shunt limit */
    }
    if (!cfg->motor.params_verified && !cfg->motor.rl_measured)
    {
        cap = AG_Min(cap, cfg->limits.unverified_current_cap_a);
    }
    /* Never command more than the ADC can see. */
    cap = AG_Min(cap, 0.95f * m->adc.cs.full_scale_amps);
    return AG_Max(cap, 0.0f);
}

static float Motor_ClampCurrent(const motor_t *m, float a)
{
    return AG_Clamp(a, 0.0f, m->current_cap);
}

static void Motor_ApplyVoltage(motor_t *m, ag_vec2_t v_ab, float vbus)
{
    if (m->cfg->motor_type == AG_MOTOR_TYPE_BLDC)
    {
        ag_phase_currents_t v = AG_InvClarke(v_ab);
        PowerStage_ApplyThreePhase(&m->ps, v.a, v.b, v.c, vbus);
    }
    else
    {
        PowerStage_ApplyHBridge(&m->ps, v_ab.x, v_ab.y, vbus);
    }
}

static void Motor_PublishState(motor_t *m, float theta_used, float omega_used, bool closed)
{
    motor_state_t *s = &m->state;
    s->mode              = m->mode;
    s->angle_cmd_rad     = SyncField_ThetaE(&m->sf);
    s->angle_applied_rad = AG_WrapPi(theta_used);
    s->mech_angle_cmd_rad= SyncField_MechAngle(&m->sf);
    s->velocity_cmd_rad_s= SyncField_MechVel(&m->sf);
    s->i_phase           = m->adc.phase;
    s->i_ab              = m->foc.i_ab;
    s->i_dq              = m->foc.i_dq;
    s->v_dq              = m->foc.v_dq;
    s->current_target_a  = closed ? AG_Abs(m->iq_cmd) : SyncField_Current(&m->sf);
    s->vbus_v            = m->adc.vbus_v;
    s->observer_locked   = Observer_Locked(&m->obs);
    s->observer_confidence = Observer_Confidence(&m->obs);
    s->position_trusted  = m->position_trusted;
    s->load              = *MotorLoad_Get(&m->load);

    float dmax = 0.0f;
    for (uint8_t i = 0; i < m->ps.duty_count; i++)
    {
        dmax = AG_Max(dmax, m->ps.duty[i]);
    }
    s->duty_max = dmax;

    float pp = (float) m->cfg->motor.pole_pairs;
    if (closed || Observer_Locked(&m->obs))
    {
        s->angle_est_rad      = Observer_Theta(&m->obs);
        s->velocity_est_rad_s = Observer_Omega(&m->obs) / pp;
        /* Mechanical estimate: commanded angle minus the observed load angle (electrical -> mechanical). */
        float delta = AG_WrapPi(theta_used - Observer_Theta(&m->obs));
        s->mech_angle_est_rad = s->mech_angle_cmd_rad - delta / pp;
    }
    else if (s->load.load_angle_valid)
    {
        s->angle_est_rad      = AG_WrapPi(theta_used - s->load.load_angle_rad);
        s->velocity_est_rad_s = s->load.bemf_ratio * s->velocity_cmd_rad_s;
        s->mech_angle_est_rad = s->mech_angle_cmd_rad - s->load.load_angle_rad / pp;
    }
    else
    {
        s->angle_est_rad      = theta_used;
        s->velocity_est_rad_s = (omega_used / pp);
        s->mech_angle_est_rad = s->mech_angle_cmd_rad;
    }
}

/* ------------------------------------------------------------------------------------------------ init / commands */

void Motor_Init(motor_t *m, ag_config_t *cfg, float vbus_divider_ratio)
{
    memset(m, 0, sizeof(*m));
    m->cfg     = cfg;
    m->dt_isr  = (float) cfg->rates.current_loop_divider / (float) cfg->rates.pwm_frequency_hz;
    m->dt_tick = 1.0f / (float) cfg->rates.motion_loop_hz;
    ContactTrace_Init(m->dt_isr);

    PowerStage_Init(&m->ps, cfg);
    AdcCurrent_Init(&m->adc, cfg, m->dt_isr, vbus_divider_ratio);
    SyncField_Init(&m->sf, cfg, m->dt_isr, m->dt_tick);
    FOC_Init(&m->foc, cfg, m->dt_isr);
    Observer_Init(&m->obs, cfg, m->dt_isr);
    MotorLoad_Init(&m->load, cfg, m->dt_isr);
    Ident_Init(&m->ident, cfg, m->dt_isr);
    AG_PI_Init(&m->speed_pi, cfg->control.speed_kp, cfg->control.speed_ki, -1.0f, 1.0f, m->dt_isr);
    AG_LPF_Init(&m->i2_filter, 2.0f, m->dt_tick);
    AG_LPF_Init(&m->damp_lpf, 5.0f, m->dt_isr);
    AG_LPF_Init(&m->rise_lpf, 160.0f, m->dt_isr);     /* 1 ms */
    FrictionMap_Clear(&m->fmap);
    m->reflex_limit = (uint16_t) AG_Max(1.0f, (cfg->control.contact_reflex_ms * 1e-3f) / m->dt_isr);

    m->mode = MOTOR_MODE_DISABLED;
    m->seq  = MOTOR_SEQ_OFF;
    m->closed_loop_allowed = false;
    m->in_closed_loop      = false;
    m->position_trusted    = false;
    m->current_cap         = Motor_ComputeCap(m);
    m->state.position_trusted = false;
}

void Motor_Enable(motor_t *m)
{
    if (m->seq != MOTOR_SEQ_OFF)
    {
        return;
    }
    m->current_cap = Motor_ComputeCap(m);
    FOC_Reset(&m->foc);
    MotorLoad_Reset(&m->load);
    Observer_Reset(&m->obs, SyncField_ThetaE(&m->sf));
    SyncField_Hold(&m->sf);
    SyncField_ForceCurrent(&m->sf, 0.0f);
    AdcCurrent_StartOffsetCal(&m->adc);
    m->cal_settle = m->cfg->current_sense.offset_cal_stage_on ? m->cfg->current_sense.offset_cal_settle_samples : 0u;
    m->in_closed_loop = false;
    m->mode = MOTOR_MODE_DISABLED;
    m->seq  = MOTOR_SEQ_CALIBRATING;   /* ISR finishes calibration, enables the stage and goes IDLE */
}

void Motor_Disable(motor_t *m)
{
    m->mode = MOTOR_MODE_DISABLED;
    m->seq  = MOTOR_SEQ_OFF;
    m->in_closed_loop = false;
    SyncField_Hold(&m->sf);
    SyncField_ForceCurrent(&m->sf, 0.0f);
    PowerStage_Enable(&m->ps, false);
    MotorLoad_Invalidate(&m->load);
    if (m->fmap.learning)
    {
        FrictionMap_LearnAbort(&m->fmap);   /* a pass cut short is not a map */
    }
}

bool Motor_IsReady(const motor_t *m)   { return m->seq == MOTOR_SEQ_READY; }
bool Motor_IsEnabled(const motor_t *m) { return m->seq != MOTOR_SEQ_OFF; }

void Motor_Align(motor_t *m, float current_a)
{
    if (!Motor_IsReady(m)) { return; }
    SyncField_Hold(&m->sf);
    SyncField_SetCurrent(&m->sf, Motor_ClampCurrent(m, current_a), m->cfg->grip.grip_ramp_a_per_s);
    m->align_timer_s = 0.0f;
    m->in_closed_loop = false;
    m->mode = MOTOR_MODE_ALIGN;
}

bool Motor_AlignDone(const motor_t *m)
{
    return (m->mode == MOTOR_MODE_ALIGN) && (m->align_timer_s >= m->cfg->control.align_time_ms * 1e-3f);
}

void Motor_MoveTo(motor_t *m, float mech_angle, float vmax, float amax, float current_a)
{
    if (!Motor_IsReady(m)) { return; }
    SyncField_SetCurrent(&m->sf, Motor_ClampCurrent(m, current_a), m->cfg->grip.grip_ramp_a_per_s);
    SyncField_MoveTo(&m->sf, mech_angle, vmax, amax);
    if (!m->in_closed_loop) { m->mode = MOTOR_MODE_SYNC_POSITION; }
}

void Motor_RunVelocity(motor_t *m, float vel, float amax, float current_a)
{
    if (!Motor_IsReady(m)) { return; }
    SyncField_SetCurrent(&m->sf, Motor_ClampCurrent(m, current_a), m->cfg->grip.grip_ramp_a_per_s);
    SyncField_RunVelocity(&m->sf, vel, m->cfg->limits.max_speed_rad_s, amax);
    if (!m->in_closed_loop) { m->mode = MOTOR_MODE_SYNC_POSITION; }
}

static void Motor_HandBackToSync(motor_t *m)
{
    float i_target = AG_Max(m->sf.i_target, 0.05f);
    float ratio    = AG_Clamp(m->iq_cmd / i_target, -1.0f, 1.0f);
    float delta    = asinf(ratio);
    uint32_t key = AG_HAL_EnterCritical();
    SyncField_SetThetaE(&m->sf, Observer_Theta(&m->obs) + delta);
    m->damp_offset_e = 0.0f;   /* the angle is defined afresh here; an old offset would step it next period */
    SyncField_ForceCurrent(&m->sf, i_target);
    m->in_closed_loop = false;
    m->closed_loop_holdoff_s = 0.3f;
    m->handback_count++;
    AG_HAL_ExitCritical(key);
    FOC_Reset(&m->foc);
}

void Motor_Hold(motor_t *m, float current_a, float ramp_a_per_s)
{
    if (!Motor_IsReady(m)) { return; }
    if (m->in_closed_loop)
    {
        Motor_HandBackToSync(m);
    }
    SyncField_Hold(&m->sf);
    SyncField_SetCurrent(&m->sf, Motor_ClampCurrent(m, current_a), ramp_a_per_s);
    m->mode = MOTOR_MODE_CURRENT_HOLD;
}

void Motor_Stop(motor_t *m)
{
    if (!Motor_IsReady(m)) { return; }
    SyncField_RunVelocity(&m->sf, 0.0f, m->cfg->limits.max_speed_rad_s, m->cfg->grip.approach_accel_rad_s2);
}

void Motor_Idle(motor_t *m)
{
    if (!Motor_IsReady(m)) { return; }
    SyncField_Hold(&m->sf);
    SyncField_SetCurrent(&m->sf, 0.0f, m->cfg->grip.grip_ramp_a_per_s);
    m->in_closed_loop = false;
    m->mode = MOTOR_MODE_IDLE;
}

void Motor_SetMechAngle(motor_t *m, float mech_angle)
{
    uint32_t key = AG_HAL_EnterCritical();
    SyncField_SetMechAngle(&m->sf, mech_angle);
    FrictionMap_Clear(&m->fmap);        /* learned in the old frame */
    AG_HAL_ExitCritical(key);
}

void Motor_SetClosedLoopAllowed(motor_t *m, bool allow)
{
    m->closed_loop_allowed = allow && (m->cfg->motor_type == AG_MOTOR_TYPE_BLDC) &&
                             (m->cfg->feedback_mode == AG_FEEDBACK_SENSORLESS) && m->obs.enabled;
    if (!m->closed_loop_allowed && m->in_closed_loop)
    {
        Motor_HandBackToSync(m);
    }
}

void Motor_StartIdent(motor_t *m, float i_test)
{
    if (!Motor_IsReady(m)) { return; }
    float v_max = 0.25f * m->adc.vbus_v;
    Ident_Start(&m->ident, Motor_ClampCurrent(m, i_test), v_max);
    SyncField_Hold(&m->sf);
    m->in_closed_loop = false;
    m->mode = MOTOR_MODE_IDENT;
}

bool Motor_IdentDone(const motor_t *m)               { return Ident_Done(&m->ident); }
const motor_ident_t *Motor_IdentResult(const motor_t *m) { return &m->ident; }

void Motor_TrustPosition(motor_t *m)
{
    m->position_trusted       = true;
    m->advance_since_stall_e  = 0.0f;
    m->state.position_trusted = true;
}

void Motor_SetStopOnContact(motor_t *m, bool enable)
{
    if (enable && !m->stop_on_contact)
    {
        m->rise_active = false;
        m->rise_on_excess = false;
        /* Set up again for every approach, so a cutoff changed on the console takes effect. */
        AG_LPF_Init(&m->rise_lpf, AG_Clamp(m->cfg->grip.rise_excess_lpf_hz, 5.0f, 2000.0f), m->dt_isr);
        m->rise_lpf.primed = false;
        m->latch_rise_valid = false;
        m->latch_on_excess = false;
        m->latch_abrupt = false;
        m->reflex_hold  = 0u;
        ContactTrace_Arm();
    }
    else if (!enable)
    {
        ContactTrace_Disarm();          /* no effect once the latch has happened */
    }
    m->stop_on_contact = enable;
    m->contact_latched = false;
    m->reflex_count    = 0u;
}

bool Motor_ContactLatched(const motor_t *m)
{
    return m->contact_latched;
}

void Motor_FrictionMapBegin(motor_t *m, float dir, float travel_rad)
{
    uint32_t key = AG_HAL_EnterCritical();
    FrictionMap_LearnStart(&m->fmap, SyncField_MechAngle(&m->sf), dir, travel_rad);
    AG_HAL_ExitCritical(key);
}

bool Motor_FrictionMapEnd(motor_t *m, bool keep)
{
    if (!keep)
    {
        uint32_t key = AG_HAL_EnterCritical();
        FrictionMap_LearnAbort(&m->fmap);
        AG_HAL_ExitCritical(key);
        return false;
    }
    /* At least a quarter of the travel has to have been seen with a usable estimate. */
    return FrictionMap_LearnFinish(&m->fmap, (uint16_t) (AG_FRICTION_MAP_BINS / 4u));
}

void Motor_FrictionMapClear(motor_t *m)
{
    uint32_t key = AG_HAL_EnterCritical();
    FrictionMap_Clear(&m->fmap);
    AG_HAL_ExitCritical(key);
}

bool Motor_FrictionMapValid(const motor_t *m)    { return m->fmap.valid; }
bool Motor_FrictionMapLearning(const motor_t *m) { return m->fmap.learning; }

/* ------------------------------------------------------------------------------------------------ current ISR */

static void Motor_IsrCalibrating(motor_t *m, const ag_hal_adc_frame_t *frame)
{
    if (m->cfg->current_sense.offset_cal_stage_on)
    {
        /* Amplifiers inside the driver: the zero has to be taken with the driver awake and every phase at 50 %
         * duty (zero voltage across the windings, low-side switches conducting at the sampling instant). */
        if (!PowerStage_IsEnabled(&m->ps))
        {
            PowerStage_Enable(&m->ps, true);   /* applies the zero vector */
        }
        if (m->cal_settle > 0u)
        {
            m->cal_settle--;                   /* wake-up and amplifier settling */
            return;
        }
    }
    else
    {
        PowerStage_Enable(&m->ps, false);
    }
    if (AdcCurrent_OffsetCalStep(&m->adc, frame))
    {
        if (!AdcCurrent_CalOk(&m->adc))
        {
            PowerStage_Enable(&m->ps, false);
            Fault_Raise(AG_FAULT_OFFSET_CAL);
            m->seq = MOTOR_SEQ_OFF;
            return;
        }
        PowerStage_Enable(&m->ps, true);
        FOC_Reset(&m->foc);
        m->mode = MOTOR_MODE_IDLE;
        m->seq  = MOTOR_SEQ_READY;
    }
}

static void Motor_IsrIdent(motor_t *m, float vbus)
{
    uint8_t axis = 0u;
    float i_axis = (m->ident.axis == 0u) ? m->foc.i_ab.x : m->foc.i_ab.y;
    float v = Ident_Step(&m->ident, i_axis, &axis);
    ag_vec2_t v_ab = { 0.0f, 0.0f };
    if (axis == 0u) { v_ab.x = v; } else { v_ab.y = v; }
    /* Keep foc frame quantities up to date for telemetry (theta = 0). */
    FOC_OpenLoopVoltage(&m->foc, &m->adc.phase, 0.0f, v_ab.x, v_ab.y);
    Motor_ApplyVoltage(m, v_ab, vbus);
    if (Ident_Done(&m->ident))
    {
        if (m->ident.state == IDENT_DONE)
        {
            Ident_Apply(&m->ident, m->cfg);
            FOC_SetGains(&m->foc, m->cfg->control.current_kp, m->cfg->control.current_ki);
            m->current_cap = Motor_ComputeCap(m);
            Observer_Init(&m->obs, m->cfg, m->dt_isr);
            Motor_Idle(m);
        }
        else
        {
            /* A failed identification means the winding or the current measurement is not what the current
             * loop assumes (open phase, dead or inverted sensing). Closing the loop on it can run away: with
             * inverted feedback the regulator is positive feedback. Leave the stage off. */
            Motor_Disable(m);
        }
    }
}

void Motor_CurrentIsr(motor_t *m, const ag_hal_adc_frame_t *frame)
{
    m->isr_count++;

    AdcCurrent_Process(&m->adc, frame, &m->ps);
    float vbus = m->adc.vbus_v;

    if (m->seq == MOTOR_SEQ_CALIBRATING)
    {
        Motor_IsrCalibrating(m, frame);
        Motor_PublishState(m, SyncField_ThetaE(&m->sf), 0.0f, false);
        return;
    }

    if (m->seq != MOTOR_SEQ_READY)
    {
        MotorLoad_Invalidate(&m->load);
        Motor_PublishState(m, SyncField_ThetaE(&m->sf), 0.0f, false);
        return;
    }

    /* Hard protection first. */
    if (m->adc.overcurrent)
    {
        Fault_Raise(frame->hw_overcurrent ? AG_FAULT_OVERCURRENT_HW : AG_FAULT_OVERCURRENT_SW);
        Motor_Disable(m);
        Motor_PublishState(m, SyncField_ThetaE(&m->sf), 0.0f, false);
        return;
    }
    if (Fault_Any() && (Fault_Get() & AG_FAULT_KILL_MASK))
    {
        Motor_Disable(m);
        Motor_PublishState(m, SyncField_ThetaE(&m->sf), 0.0f, false);
        return;
    }

    SyncField_IsrUpdate(&m->sf);
    /* The field angle is the position reference plus a small, bounded damping offset (never a drift). */
    float theta_cmd = AG_WrapPi(SyncField_ThetaE(&m->sf) + m->damp_offset_e);
    float omega_cmd = SyncField_OmegaE(&m->sf);
    float i_mag     = SyncField_Current(&m->sf);
    float v_max     = PowerStage_MaxPhaseVoltage(&m->ps, vbus);

    if (m->mode == MOTOR_MODE_IDENT)
    {
        Motor_IsrIdent(m, vbus);
        MotorLoad_Invalidate(&m->load);
        Motor_PublishState(m, 0.0f, 0.0f, false);
        return;
    }

    if (m->mode == MOTOR_MODE_DISABLED)
    {
        PowerStage_ApplyZero(&m->ps);
        MotorLoad_Invalidate(&m->load);
        Motor_PublishState(m, theta_cmd, omega_cmd, false);
        return;
    }

    /* ---- closed-loop handover (BLDC sensorless) ---- */
    if (m->closed_loop_holdoff_s > 0.0f)
    {
        m->closed_loop_holdoff_s -= m->dt_isr;
    }
    bool observer_ok = m->obs.enabled && Observer_Locked(&m->obs);
    if (!m->in_closed_loop && m->closed_loop_allowed && observer_ok && (m->closed_loop_holdoff_s <= 0.0f) &&
        (m->mode == MOTOR_MODE_SYNC_POSITION) && SyncField_Moving(&m->sf))
    {
        float delta_now = AG_WrapPi(theta_cmd - Observer_Theta(&m->obs));
        if (AG_Abs(delta_now) < AG_HALF_PI + m->cfg->control.sensorless_switch_angle_tol_rad)
        {
            m->in_closed_loop = true;
            m->handover_count++;
            /* Torque continuity: iq = I sin(delta). */
            m->iq_cmd = i_mag * sinf(delta_now);
            AG_PI_Reset(&m->speed_pi);
            m->speed_pi.integrator = m->iq_cmd;
        }
    }
    if (m->in_closed_loop && !observer_ok)
    {
        /* Observer lost (speed collapsed = contact or stall): hand back to the synchronous drive. */
        Motor_HandBackToSync(m);
        theta_cmd = SyncField_ThetaE(&m->sf);
        i_mag     = SyncField_Current(&m->sf);
    }

    ag_vec2_t v_ab;
    if (m->in_closed_loop)
    {
        /* Velocity control through iq using the observed speed; iq limited to the commanded current level. */
        float omega_hat = Observer_Omega(&m->obs);
        float omega_ref = omega_cmd;
        AG_PI_SetLimits(&m->speed_pi, -i_mag, i_mag);
        m->iq_cmd = AG_PI_Update(&m->speed_pi, omega_ref - omega_hat);
        float theta_r = Observer_Theta(&m->obs);
        v_ab = FOC_Update(&m->foc, &m->adc.phase, theta_r, 0.0f, m->iq_cmd, omega_hat, v_max);
        Motor_ApplyVoltage(m, v_ab, vbus);
        Observer_Update(&m->obs, m->foc.v_ab, m->foc.i_ab);
        /* Load from the rotor frame: load metric = |iq| / I limit, torque = Kt iq. */
        float delta = AG_HALF_PI * ((m->iq_cmd >= 0.0f) ? 1.0f : -1.0f);
        MotorLoad_UpdateFromAngle(&m->load, delta, m->foc.i_dq.y, i_mag, true, omega_hat, omega_cmd);
        m->load.out.load_metric = (i_mag > 1e-3f) ? AG_Clamp(AG_Abs(m->iq_cmd) / i_mag, 0.0f, 1.0f) : 0.0f;
        Motor_PublishState(m, theta_r + delta, omega_hat, true);
    }
    else
    {
        /* Synchronous drive: current vector on the commanded axis (id = I, iq = 0). */
        float id_ref = i_mag;
        if (m->mode == MOTOR_MODE_IDLE) { id_ref = 0.0f; }
        v_ab = FOC_Update(&m->foc, &m->adc.phase, theta_cmd, id_ref, 0.0f, omega_cmd, v_max);
        Motor_ApplyVoltage(m, v_ab, vbus);
        /* The observer matters where the closed loop may take over; a profile that never uses the closed
         * loop can switch it off here (control.observer_in_sync_drive) to save interrupt time. */
        if (m->closed_loop_allowed || m->cfg->control.observer_in_sync_drive)
        {
            Observer_Update(&m->obs, m->foc.v_ab, m->foc.i_ab);
        }

        /* Load estimation in the synchronous drive always uses the voltage model: it reacts within a
         * millisecond, whereas the observer's PLL lags by tens of milliseconds when the rotor stops, which is
         * exactly the moment that matters. The observer angle is still published for telemetry/closed loop. */
        bool  delta_ok = false;
        float delta_est = 0.0f;
        if ((m->mode == MOTOR_MODE_IDLE) || (i_mag < 0.02f))
        {
            MotorLoad_Invalidate(&m->load);
        }
        else
        {
            MotorLoad_UpdateVoltageModel(&m->load, m->foc.v_dq, m->foc.i_dq, omega_cmd, i_mag);
            delta_ok  = m->load.delta_fast_valid;
            delta_est = m->load.delta_fast;
        }

        /* I/f damping. The synchronous drive is a lightly damped spring (torque ~ sin(load angle)); feeding the
         * load-angle deviation back into the field speed adds the missing damping term (the same idea as the
         * e_d-based "open-loop damping" in vendor sensorless stacks). The slow LPF removes the steady operating
         * point so only the oscillation is fed back. */
        {
            float gain = m->cfg->control.sync_damping_gain;
            if ((gain > 0.0f) && delta_ok && SyncField_Moving(&m->sf) &&
                (AG_Abs(omega_cmd) > m->cfg->motor.bemf_speed_floor_rad_s))
            {
                if (!m->damp_lpf.primed)
                {
                    AG_LPF_Reset(&m->damp_lpf, delta_est);
                }
                float mean = AG_LPF_Update(&m->damp_lpf, delta_est);
                float corr = -gain * AG_WrapPi(delta_est - mean);
                float lim  = 0.3f * AG_Abs(omega_cmd);
                m->damp_corr = AG_Clamp(corr, -lim, lim);
                /* Integrate into a bounded offset so the field can never walk away from the position reference. */
                m->damp_offset_e = AG_Clamp(m->damp_offset_e + m->damp_corr * m->dt_isr, -0.3f, 0.3f);
            }
            else
            {
                /* Estimate not usable this period: hold the slow average, decay the offset toward zero. */
                m->damp_corr = 0.0f;
                m->damp_offset_e *= 0.999f;
                if (!SyncField_Moving(&m->sf))
                {
                    /* The field has stopped with the offset still in it (a contact stop leaves it at its limit,
                     * retarded). Dropping it here would step the field by up to 0.3 rad into the object at the
                     * very moment of contact [bench 2026-11-22: +0.29 rad in one sample on all four grabs]. The
                     * field stays where it is and the reference is moved to it instead. */
                    m->damp_lpf.primed = false;
                    if (m->damp_offset_e != 0.0f)
                    {
                        SyncField_AbsorbOffset(&m->sf, m->damp_offset_e);
                        m->damp_offset_e = 0.0f;
                    }
                }
            }
        }

        const motor_load_estimate_t *le = MotorLoad_Get(&m->load);

        /* Friction map, learning pass: the estimate against the applied position, while the field moves. */
        if (m->fmap.learning && m->load.delta_fast_valid && SyncField_Moving(&m->sf))
        {
            float dir_now = (omega_cmd >= 0.0f) ? 1.0f : -1.0f;
            if (dir_now == m->fmap.dir)
            {
                FrictionMap_LearnSample(&m->fmap,
                                        SyncField_MechAngle(&m->sf) + m->damp_offset_e / (float) m->cfg->motor.pole_pairs,
                                        dir_now * m->load.delta_fast);
            }
        }

        /* Contact reflex: the approach keeps loading the object until the rotor lags by the configured load
         * angle (the finger is then pressing with ~sin(target) of the pull-out torque) or the rotor stalls; the
         * field is frozen within a few periods so a stiff object is met before a pole slips. */
        if (m->stop_on_contact && (m->mode == MOTOR_MODE_SYNC_POSITION) && SyncField_Moving(&m->sf) &&
            !m->contact_latched)
        {
            float sgn = (omega_cmd >= 0.0f) ? 1.0f : -1.0f;
            /* Load rise: remember where the field was the last time the load angle left the free-running band
             * (upward crossing of rise_start_rad). From there to the first sign of the stop condition the field
             * travels the growth of the load angle plus however far the object gave way while the torque built
             * up (evaluated at the latch below). Falling back below the band drops the start, so ripple during
             * the free approach keeps moving it forward; the moment of the drop is kept because the estimate
             * also bounces down for a few milliseconds when the rotor hits something stiff, just before the
             * stall is confirmed. */
            float rise_mech = SyncField_MechAngle(&m->sf) + m->damp_offset_e / (float) m->cfg->motor.pole_pairs;
            /* With a friction map: what the mechanism alone reads at this position is taken off first, so the
             * stop and the measurement see the object and not the mechanism. [bench 2026-11-24, on the screw
             * vise tried first: once per turn its friction by itself brought the load angle to the start of the
             * measuring window; the stops fell on that bump, one screw turn apart, whatever was in the jaws.] */
            float base    = 0.0f;
            bool  use_map = (m->cfg->grip.friction_map_enabled != 0.0f) && (sgn == m->fmap.dir) &&
                            FrictionMap_Lookup(&m->fmap, rise_mech, &base);
            float excess  = 0.0f;
            if (m->load.delta_fast_valid)
            {
                m->delta_valid_isr = m->isr_count;
                float d     = sgn * m->load.delta_fast;
                float start = m->cfg->grip.rise_start_rad;
                float q     = d;             /* what the start of the measurement is judged on */
                float hyst  = 0.05f;
                excess = d - base;
                if (use_map)
                {
                    /* The excess is a small difference of two noisy numbers; averaging and a wider hysteresis
                     * keep its ripple from starting or dropping the measurement. [bench 2026-11-25, geared
                     * finger: the estimate ripples by 0.1 rad at 20 to 130 Hz while the gears turn, and a
                     * sponge holds the excess near the start level for 3 rad of travel. Every dip below it
                     * restarted the window and the sponge read like a block. There the window is dropped only
                     * when a 3 ms average is back on the learned level.] */
                    if (!m->rise_lpf.primed) { AG_LPF_Reset(&m->rise_lpf, excess); }
                    q     = AG_LPF_Update(&m->rise_lpf, excess);
                    start = m->cfg->grip.rise_excess_start_rad;
                    hyst  = AG_Clamp(m->cfg->grip.rise_excess_drop_frac, 0.1f, 1.0f) * start;
                }
                if (!m->rise_active)
                {
                    if (q >= start)
                    {
                        m->rise_active      = true;
                        m->rise_on_excess   = use_map;
                        m->rise_theta_start = rise_mech;
                        m->rise_delta_start = d;
                        m->rise_base_start  = base;
                    }
                }
                else if ((q < start - hyst) || (m->rise_on_excess != use_map))
                {
                    m->rise_active   = false;
                    m->rise_drop_isr = m->isr_count;
                }
            }
            /* Load path: the load angle reached its target (primary, fast). With a map also: it is far enough
             * above what the mechanism alone reads here. The absolute level stays in force either way. */
            bool load_hit  = m->load.delta_fast_valid &&
                             ((sgn * m->load.delta_fast >= m->cfg->grip.load_angle_target_rad) ||
                              (use_map && (excess >= m->cfg->grip.contact_excess_rad)));
            /* Stall path: back-EMF collapsed. Needs a longer debounce because stick-slip and detent ripple make
             * the rotor speed dip briefly during a normal approach. */
            bool stall_hit = m->load.ratio_fast_valid &&
                             (m->load.ratio_fast < 0.7f * m->cfg->contact.bemf_ratio_threshold);
            m->trace_flags = (uint8_t) ((load_hit ? CTRACE_F_LOAD_HIT : 0u) | (stall_hit ? CTRACE_F_STALL_HIT : 0u) |
                                        (m->rise_active ? CTRACE_F_RISE_ACTIVE : 0u));
            if ((m->reflex_count == 0u) && (load_hit || stall_hit))
            {
                /* First sign of the stop condition in this run of the debounce counter: the end of the rise. On
                 * the stall path the estimate is no longer usable there and the target is assumed. */
                if (use_map && load_hit && !m->rise_active)
                {
                    /* The excess went from the start level to the stop level faster than the millisecond its
                     * average takes: the rise is all here, with no travel to speak of. */
                    m->rise_active      = true;
                    m->rise_on_excess   = true;
                    m->rise_theta_start = rise_mech;
                    m->rise_delta_start = base + m->cfg->grip.rise_excess_start_rad;
                    m->rise_base_start  = base;
                }
                m->rise_theta_end = rise_mech;
                m->rise_base_end  = base;
                m->rise_delta_end = load_hit ? (sgn * m->load.delta_fast)
                                             : (use_map ? AG_Min(m->cfg->grip.load_angle_target_rad,
                                                                 base + m->cfg->grip.contact_excess_rad)
                                                        : m->cfg->grip.load_angle_target_rad);
            }
            /* Once the counter is running, a period in which the estimate has gone unusable is not evidence
             * that the rotor turns freely: the estimate goes unusable exactly because the rotor has been
             * braked. Such periods hold the counter instead of decaying it, for at most 10 ms in a row.
             * [bench 2026-11-22: a firm grab made the estimate flicker in and out while the back-EMF ratio sat
             * between the two thresholds; the counter went up and down for 20 ms and the field ran on to a
             * true load angle of 2.3 rad before it stopped.] */
            if (load_hit)       { m->reflex_count += 3u; m->reflex_hold = 0u; }
            else if (stall_hit) { m->reflex_count += 1u; m->reflex_hold = 0u; }
            else if ((m->reflex_count > 0u) && !m->load.delta_fast_valid &&
                     (m->reflex_hold < (uint16_t) (0.010f / m->dt_isr)))
            {
                m->reflex_hold++;
            }
            else if (m->reflex_count > 0u) { m->reflex_count--; }
            if (m->reflex_count >= m->reflex_limit)
            {
                SyncField_Hold(&m->sf);
                m->mode = MOTOR_MODE_CURRENT_HOLD;
                /* Snapshot for the standstill tracker: odometer start and the last dynamic load angle. */
                m->latch_int_d       = le->bemf_int_d_vs;
                m->latch_int_q       = le->bemf_int_q_vs;
                m->latch_int_abs     = le->bemf_int_abs_vs;
                m->latch_delta_fast  = m->load.delta_fast;
                m->latch_delta_valid = m->load.delta_fast_valid;
                m->latch_time_us     = AG_HAL_TimeUs();
                /* Usable if a rise is in progress, or was dropped within the last 20 ms (the bounce before a
                 * stall is confirmed), and it ended above where it started. */
                bool recent_drop = (uint32_t) (m->isr_count - m->rise_drop_isr) <= (uint32_t) (0.020f / m->dt_isr);
                /* On the excess over a friction map the load angle itself may even have fallen during the
                 * rise (the object taking up load while the mechanism lets go): what must have grown is the
                 * excess. */
                float rise_gain = m->rise_on_excess
                                      ? ((m->rise_delta_end - m->rise_base_end) - (m->rise_delta_start - m->rise_base_start))
                                      : (m->rise_delta_end - m->rise_delta_start);
                m->latch_rise_valid      = (m->rise_active || recent_drop) && (rise_gain > 0.0f);
                m->latch_on_excess       = m->rise_on_excess;
                m->latch_rise_base0      = m->rise_on_excess ? m->rise_base_start : 0.0f;
                m->latch_rise_base1      = m->rise_on_excess ? m->rise_base_end : 0.0f;
                /* No rise, latched by the stall path, and the estimate was usable until at most 30 ms ago: it
                 * never saw the load angle grow because the rotor was stopped within a few milliseconds. That
                 * is itself the mark of a stiff stop. (Without a recently working estimate nothing is claimed:
                 * a move too slow for the estimator would otherwise call everything stiff.) */
                m->latch_abrupt          = !m->latch_rise_valid && !load_hit && stall_hit &&
                                           ((uint32_t) (m->isr_count - m->delta_valid_isr) <= (uint32_t) (0.030f / m->dt_isr));
                m->latch_rise_travel_rad = AG_Abs(m->rise_theta_end - m->rise_theta_start);
                m->latch_rise_delta0     = m->rise_delta_start;
                m->latch_rise_delta1     = AG_Min(m->rise_delta_end, AG_HALF_PI);
                m->rise_active = false;
                ContactTrace_Latch(m->latch_time_us, sgn);
                m->contact_latched = true;
                m->damp_corr = 0.0f;
                m->reflex_count = 0u;
            }
        }

        /* Position trust: a stall that persists while the field keeps advancing means poles were slipped. */
        if (le->stall_detected && SyncField_Moving(&m->sf))
        {
            m->advance_since_stall_e += AG_Abs(omega_cmd) * m->dt_isr;
            if (m->advance_since_stall_e > AG_TWO_PI)
            {
                m->position_trusted = false;
            }
        }
        else if (!le->stall_detected)
        {
            m->advance_since_stall_e = 0.0f;
        }
        /* Contact trace: what the reflex saw this period, where the field was and where the rotor really was. */
        ContactTrace_Sample(m->load.delta_fast, m->load.ratio_fast,
                            SyncField_MechAngle(&m->sf) + m->damp_offset_e / (float) m->cfg->motor.pole_pairs,
                            AG_HAL_RefRawCount(), m->reflex_count,
                            (uint8_t) (m->trace_flags | (m->load.delta_fast_valid ? CTRACE_F_DELTA_VALID : 0u) |
                                       (m->load.ratio_fast_valid ? CTRACE_F_RATIO_VALID : 0u)));
        m->trace_flags = 0u;
        Motor_PublishState(m, theta_cmd, omega_cmd, false);
    }
}

/* ------------------------------------------------------------------------------------------------ tick */

void Motor_Tick(motor_t *m)
{
    const ag_config_t *cfg = m->cfg;

    SyncField_Tick(&m->sf);

    if (m->mode == MOTOR_MODE_ALIGN)
    {
        m->align_timer_s += m->dt_tick;
    }

    if (m->seq != MOTOR_SEQ_READY)
    {
        m->isr_count_last_tick = m->isr_count;
        return;
    }

    /* ADC/ISR watchdog: frames must keep arriving while the stage is enabled. */
    if (m->isr_count == m->isr_count_last_tick)
    {
        if (++m->isr_missing_ticks >= 5u)
        {
            Fault_Raise(AG_FAULT_ADC_TIMEOUT);
            Motor_Disable(m);
            return;
        }
    }
    else
    {
        m->isr_missing_ticks = 0u;
    }
    m->isr_count_last_tick = m->isr_count;

    /* External driver fault pin. */
    if (AG_HAL_DriverFault())
    {
        Fault_Raise(AG_FAULT_DRIVER);
        Motor_Disable(m);
        return;
    }

    /* Bus voltage window (only when measured). */
    if (m->adc.vbus_measured)
    {
        if ((m->adc.vbus_v < cfg->limits.vbus_min_v) || (m->adc.vbus_v > cfg->limits.vbus_max_v))
        {
            Fault_Raise(AG_FAULT_VBUS);
            Motor_Disable(m);
            return;
        }
    }

    /* RMS current and time above rating. */
    float i2 = m->state.i_dq.x * m->state.i_dq.x + m->state.i_dq.y * m->state.i_dq.y;
    m->i_rms = sqrtf(AG_LPF_Update(&m->i2_filter, i2));
    if (m->i_rms > cfg->limits.max_rms_current_a)
    {
        m->over_rated_s += m->dt_tick;
        if (m->over_rated_s > cfg->limits.max_current_duration_s)
        {
            Fault_Raise(AG_FAULT_CURRENT_DURATION);
            Motor_Disable(m);
            return;
        }
    }
    else
    {
        m->over_rated_s = AG_Max(0.0f, m->over_rated_s - m->dt_tick);
    }

    /* Shunt dissipation against the derated rating when the rating is known. */
    float p_limit = cfg->current_sense.shunt_power_rating_w * cfg->current_sense.shunt_derating;
    if (p_limit > 0.0f)
    {
        for (uint8_t ch = 0; ch < cfg->current_sense.channel_count; ch++)
        {
            if (m->adc.cs.power_w[ch] > p_limit)
            {
                Fault_Raise(AG_FAULT_SHUNT_POWER);
                Motor_Disable(m);
                return;
            }
        }
    }

    /* Mechanical speed limit on the commanded profile. */
    if (AG_Abs(SyncField_MechVel(&m->sf)) > cfg->limits.max_speed_rad_s * 1.05f)
    {
        Fault_Raise(AG_FAULT_OVERSPEED);
        Motor_Disable(m);
        return;
    }

    /* Sustained voltage saturation (open phase, wrong R/L, bus too low): informational, not a kill fault. */
    if (m->ps.saturated && (m->mode != MOTOR_MODE_IDENT))
    {
        if (++m->saturated_ticks >= 50u)
        {
            Fault_Raise(AG_FAULT_OVERDUTY);
            m->saturated_ticks = 0u;
        }
    }
    else
    {
        m->saturated_ticks = 0u;
    }
}

/* ------------------------------------------------------------------------------------------------ snapshot */

void Motor_Snapshot(const motor_t *m, motor_state_t *out)
{
    uint32_t key = AG_HAL_EnterCritical();
    *out = m->state;
    AG_HAL_ExitCritical(key);
}

bool Motor_TargetReached(const motor_t *m)
{
    return SyncField_Reached(&m->sf);
}

float Motor_CurrentCap(const motor_t *m)
{
    return m->current_cap;
}
