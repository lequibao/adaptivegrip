/**
 * @file sync_field.c
 * @brief See sync_field.h.
 */
#include "motor/sync_field.h"

void SyncField_Init(sync_field_t *sf, const ag_config_t *cfg, float dt_isr, float dt_tick)
{
    sf->cfg        = cfg;
    sf->dt_isr     = dt_isr;
    sf->pole_pairs = (float) cfg->motor.pole_pairs;
    AG_Profile_Init(&sf->profile, 0.0f, cfg->limits.max_speed_rad_s, cfg->grip.approach_accel_rad_s2, dt_tick);
    sf->motion          = SYNC_MOTION_HOLD;
    sf->target_mech     = 0.0f;
    sf->velocity_target = 0.0f;
    sf->vel_cmd         = 0.0f;
    sf->mech_angle      = 0.0f;
    sf->theta_e         = 0.0f;
    sf->omega_e         = 0.0f;
    AG_Ramp_Init(&sf->current_ramp, 1.0f, 0.0f, dt_isr);
    sf->i_ref          = 0.0f;
    sf->i_target       = 0.0f;
    sf->target_reached = true;
}

void SyncField_SetMechAngle(sync_field_t *sf, float mech_angle)
{
    /* Keep theta_e continuous: shift the mechanical reference only. */
    sf->mech_angle  = mech_angle;
    sf->profile.pos = mech_angle;
    sf->target_mech = mech_angle;
}

void SyncField_MoveTo(sync_field_t *sf, float target_mech, float vmax, float amax)
{
    sf->profile.vmax   = AG_Min(vmax, sf->cfg->limits.max_speed_rad_s);
    sf->profile.amax   = amax;
    sf->target_mech    = target_mech;
    sf->motion         = SYNC_MOTION_TARGET;
    sf->target_reached = false;
}

void SyncField_RunVelocity(sync_field_t *sf, float vel, float vmax, float amax)
{
    sf->profile.vmax    = AG_Min(vmax, sf->cfg->limits.max_speed_rad_s);
    sf->profile.amax    = amax;
    sf->velocity_target = vel;
    sf->motion          = SYNC_MOTION_VELOCITY;
    sf->target_reached  = false;
}

void SyncField_Hold(sync_field_t *sf)
{
    sf->motion         = SYNC_MOTION_HOLD;
    sf->vel_cmd        = 0.0f;
    sf->profile.vel    = 0.0f;
    sf->target_reached = true;
}

void SyncField_SetCurrent(sync_field_t *sf, float amps, float ramp_a_per_s)
{
    sf->i_target = AG_Max(0.0f, amps);
    sf->current_ramp.rate_per_s = (ramp_a_per_s > 0.0f) ? ramp_a_per_s : 1e6f;
}

void SyncField_ForceCurrent(sync_field_t *sf, float amps)
{
    sf->i_target = AG_Max(0.0f, amps);
    AG_Ramp_Set(&sf->current_ramp, sf->i_target);
    sf->i_ref = sf->i_target;
}

void SyncField_Tick(sync_field_t *sf)
{
    /* The ISR-integrated angle is the truth; the planner continues from it. */
    sf->profile.pos = sf->mech_angle;
    switch (sf->motion)
    {
        case SYNC_MOTION_TARGET:
            if (AG_Profile_Step(&sf->profile, sf->target_mech))
            {
                sf->target_reached = true;
                sf->motion = SYNC_MOTION_HOLD;
                sf->vel_cmd = 0.0f;
            }
            else
            {
                sf->vel_cmd = sf->profile.vel;
            }
            break;
        case SYNC_MOTION_VELOCITY:
            AG_Profile_Run(&sf->profile, sf->velocity_target);
            sf->vel_cmd = sf->profile.vel;
            break;
        case SYNC_MOTION_HOLD:
        default:
            sf->vel_cmd = 0.0f;
            break;
    }
}

void SyncField_IsrUpdate(sync_field_t *sf)
{
    float v = sf->vel_cmd;
    sf->mech_angle += v * sf->dt_isr;
    sf->omega_e     = v * sf->pole_pairs;
    sf->theta_e     = AG_WrapPi(sf->theta_e + sf->omega_e * sf->dt_isr);
    sf->i_ref       = AG_Ramp_Update(&sf->current_ramp, sf->i_target);
}

void SyncField_SetThetaE(sync_field_t *sf, float theta_e)
{
    sf->theta_e = AG_WrapPi(theta_e);
}

void SyncField_AbsorbOffset(sync_field_t *sf, float offset_e)
{
    sf->theta_e     = AG_WrapPi(sf->theta_e + offset_e);
    sf->mech_angle += offset_e / sf->pole_pairs;
}
