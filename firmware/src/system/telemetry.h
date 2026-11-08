/**
 * @file telemetry.h
 * @brief Non-blocking CSV telemetry over the HAL UART (brief section 24).
 *
 * One line per period, fields in this order (header line sent once on start and on request):
 *   t_ms, motor, state, finger_cmd_rad, finger_est_rad, vel_rad_s, ia, ib, ic, id, iq, duty, torque_nm,
 *   rel_load, contact_conf, contact, object, faults, load_angle, bemf_ratio, bemf_v, obs_lock, vbus, i_target, trusted
 */
#ifndef AG_TELEMETRY_H
#define AG_TELEMETRY_H

#include "ag_types.h"
#include "gripper/gripper.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    const ag_config_t *cfg;
    bool   enabled;
    bool   header_pending;
    uint32_t lines_sent;
    uint32_t lines_dropped;
} telemetry_t;

void Telemetry_Init(telemetry_t *t, const ag_config_t *cfg);
void Telemetry_Enable(telemetry_t *t, bool enable);
void Telemetry_RequestHeader(telemetry_t *t);
/** Build and send one line if the UART has room; never blocks. */
void Telemetry_Emit(telemetry_t *t, const gripper_t *g, uint32_t time_ms);

#ifdef __cplusplus
}
#endif

#endif /* AG_TELEMETRY_H */
