/**
 * @file command.h
 * @brief Line-oriented ASCII command interface over the HAL console (brief section 25).
 *
 * Commands: enable, disable, home, open, close, hold, release, status, faults, clear_fault, ident,
 *           set_current <A>, set_torque <Nm>, set_speed <rad/s>, set_force <N> (only when meaningful),
 *           telemetry on|off|header, set <param> <value>, get <param>, params, help.
 * Responses start with "ok" or "err". Runtime-settable parameters (see command.c) cover the values that
 * must be measured on hardware so bring-up does not need a reflash for every change.
 */
#ifndef AG_COMMAND_H
#define AG_COMMAND_H

#include "ag_types.h"
#include "gripper/gripper.h"
#include "system/telemetry.h"
#include "system/ref_angle.h"

#ifdef __cplusplus
extern "C" {
#endif

#define COMMAND_LINE_MAX 96u

typedef struct
{
    ag_config_t *cfg;
    gripper_t   *gripper;
    telemetry_t *telemetry;
    char         line[COMMAND_LINE_MAX];
    size_t       len;
    uint32_t     commands_ok;
    uint32_t     commands_err;
} command_t;

void Command_Init(command_t *c, ag_config_t *cfg, gripper_t *gripper, telemetry_t *telemetry);
/** Optional reference encoder for the `enc` command. */
void Command_SetRef(command_t *c, ref_angle_t *ref);
/** Pull bytes from the console and execute complete lines. Call from the main loop. */
void Command_Poll(command_t *c);
/** Execute one line directly (tests / scripted sequences). Response is written to the console. */
void Command_Execute(command_t *c, const char *line);

#ifdef __cplusplus
}
#endif

#endif /* AG_COMMAND_H */
