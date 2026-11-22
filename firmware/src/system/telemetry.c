/**
 * @file telemetry.c
 * @brief See telemetry.h.
 */
#include <string.h>
#include "system/telemetry.h"
#include "system/fmt.h"
#include "hal/ag_hal.h"

#define TELEMETRY_LINE_MAX 360u

static const char s_header[] =
    "t_ms,motor,state,finger_cmd_rad,finger_est_rad,vel_rad_s,ia,ib,ic,id,iq,duty,torque_nm,"
    "rel_load,contact_conf,contact,object,faults,load_angle,bemf_ratio,bemf_v,obs_lock,vbus,i_target,trusted,"
    "enc_rad,enc_vel,delta_true,enc_ok\n";

void Telemetry_Init(telemetry_t *t, const ag_config_t *cfg)
{
    t->cfg            = cfg;
    t->enabled        = true;
    t->header_pending = true;
    t->lines_sent     = 0u;
    t->lines_dropped  = 0u;
    t->ref            = NULL;
}

void Telemetry_SetRef(telemetry_t *t, const ref_angle_t *ref)
{
    t->ref = ref;
}

void Telemetry_Enable(telemetry_t *t, bool enable)
{
    t->enabled = enable;
    if (enable)
    {
        t->header_pending = true;
    }
}

void Telemetry_RequestHeader(telemetry_t *t)
{
    t->header_pending = true;
}

static void Telemetry_Field(fmt_t *f, float v, uint8_t decimals)
{
    Fmt_Float(f, v, decimals);
    Fmt_Char(f, ',');
}

void Telemetry_Emit(telemetry_t *t, const gripper_t *g, uint32_t time_ms)
{
    if (!t->enabled)
    {
        return;
    }
    if (t->header_pending)
    {
        if (AG_HAL_UartTxFree() < sizeof(s_header))
        {
            return;
        }
        AG_HAL_UartWrite((const uint8_t *) s_header, sizeof(s_header) - 1u);
        t->header_pending = false;
    }

    char line[TELEMETRY_LINE_MAX];
    fmt_t f;
    Fmt_Init(&f, line, sizeof(line));

    const gripper_status_t *gs = Gripper_Status(g);
    const motor_state_t    *ms = Gripper_MotorState(g);

    Fmt_UInt(&f, time_ms);                      Fmt_Char(&f, ',');
    Fmt_Str(&f, Config_MotorTypeName(t->cfg->motor_type)); Fmt_Char(&f, ',');
    Fmt_Str(&f, Gripper_StateName(gs->state));  Fmt_Char(&f, ',');
    Telemetry_Field(&f, gs->finger_angle_cmd_rad, 4);
    Telemetry_Field(&f, gs->finger_angle_est_rad, 4);
    Telemetry_Field(&f, ms->velocity_est_rad_s, 3);
    Telemetry_Field(&f, ms->i_phase.a, 3);
    Telemetry_Field(&f, ms->i_phase.b, 3);
    Telemetry_Field(&f, (t->cfg->motor_type == AG_MOTOR_TYPE_BLDC) ? ms->i_phase.c : 0.0f, 3);
    Telemetry_Field(&f, ms->i_dq.x, 3);
    Telemetry_Field(&f, ms->i_dq.y, 3);
    Telemetry_Field(&f, ms->duty_max, 3);
    Telemetry_Field(&f, ms->load.torque_valid ? ms->load.estimated_torque_nm : 0.0f, 4);
    Telemetry_Field(&f, gs->force.relative_load, 3);
    Telemetry_Field(&f, ms->load.contact_confidence, 2);
    Fmt_UInt(&f, (gs->state == GRIPPER_CONTACT || gs->state == GRIPPER_GRIP || gs->state == GRIPPER_HOLD) ? 1u : 0u);
    Fmt_Char(&f, ',');
    Fmt_Str(&f, Compliance_ClassName(gs->object_class)); Fmt_Char(&f, ',');
    Fmt_Hex(&f, gs->faults); Fmt_Char(&f, ',');
    Telemetry_Field(&f, ms->load.load_angle_valid ? ms->load.load_angle_rad : 0.0f, 3);
    Telemetry_Field(&f, ms->load.bemf_ratio, 3);
    Telemetry_Field(&f, ms->load.bemf_mag_v, 3);
    Fmt_UInt(&f, ms->observer_locked ? 1u : 0u); Fmt_Char(&f, ',');
    Telemetry_Field(&f, ms->vbus_v, 2);
    Telemetry_Field(&f, ms->current_target_a, 3);
    Fmt_UInt(&f, ms->position_trusted ? 1u : 0u);
    Fmt_Char(&f, ',');
    const ref_angle_t *ref = t->ref;
    bool ref_ok = (ref != NULL) && ref->present;
    Telemetry_Field(&f, ref_ok ? ref->enc_rad : 0.0f, 4);
    Telemetry_Field(&f, ref_ok ? ref->enc_vel_rad_s : 0.0f, 3);
    Telemetry_Field(&f, (ref_ok && ref->zeroed) ? ref->delta_true_rad : 0.0f, 3);
    Fmt_UInt(&f, ref_ok ? (ref->zeroed ? 2u : 1u) : 0u);
    Fmt_Char(&f, '\n');

    if (f.overflow || (AG_HAL_UartTxFree() < f.len))
    {
        t->lines_dropped++;
        return;
    }
    AG_HAL_UartWrite((const uint8_t *) line, f.len);
    t->lines_sent++;
}
