/**
 * @file command.c
 * @brief See command.h.
 */
#include <string.h>
#include "system/command.h"
#include "system/fmt.h"
#include "system/fault_manager.h"
#include "hal/ag_hal.h"
#include "math/ag_math.h"
#include "motor/contact_trace.h"

#define RESP_MAX 480u

typedef struct
{
    const char *name;
    size_t      offset;     /**< Offset of the float inside ag_config_t. */
    const char *unit;
} param_desc_t;

#define PARAM(nm, field, unit) { nm, offsetof(ag_config_t, field), unit }

static const param_desc_t s_params[] =
{
    PARAM("shunt_ohm",       current_sense.shunt_resistance_ohm,   "ohm"),
    PARAM("shunt_w",         current_sense.shunt_power_rating_w,   "W"),
    PARAM("amp_gain",        current_sense.amplifier_gain_v_per_v, "V/V"),
    PARAM("amp_offset",      current_sense.amplifier_offset_v,     "V"),
    PARAM("max_i",           current_sense.max_phase_current_a,    "A"),
    PARAM("motor_r",         motor.phase_resistance_ohm,           "ohm"),
    PARAM("motor_l",         motor.phase_inductance_h,             "H"),
    PARAM("motor_kt",        motor.kt_nm_per_a,                    "Nm/A"),
    PARAM("motor_rated_i",   motor.rated_current_a,                "A"),
    PARAM("motor_max_i",     motor.max_current_a,                  "A"),
    PARAM("limit_i",         limits.max_phase_current_a,           "A"),
    PARAM("r_unc",           motor.resistance_uncertainty,         "-"),
    PARAM("ratio",           mechanics.motor_to_finger_ratio,      "-"),
    PARAM("closing_dir",     mechanics.closing_direction,          "-"),
    PARAM("session_home",    mechanics.session_home,               "-"),
    PARAM("efficiency",      mechanics.transmission_efficiency,    "-"),
    PARAM("finger_len",      mechanics.finger_length_m,            "m"),
    PARAM("contact_radius",  mechanics.effective_contact_radius_m, "m"),
    PARAM("finger_max",      mechanics.finger_max_angle_rad,       "rad"),
    PARAM("approach_v",      grip.approach_speed_rad_s,            "rad/s"),
    PARAM("approach_i",      grip.approach_current_a,              "A"),
    PARAM("approach_a",      grip.approach_accel_rad_s2,           "rad/s2"),
    PARAM("load_target",     grip.load_angle_target_rad,           "rad"),
    PARAM("rise_start",      grip.rise_start_rad,                  "rad"),
    PARAM("exc_stop",        grip.contact_excess_rad,              "rad"),
    PARAM("exc_start",       grip.rise_excess_start_rad,           "rad"),
    PARAM("exc_drop",        grip.rise_excess_drop_frac,           "-"),
    PARAM("exc_lpf",         grip.rise_excess_lpf_hz,              "Hz"),
    PARAM("fmap",            grip.friction_map_enabled,            "-"),
    PARAM("fmap_auto",       grip.friction_map_auto_learn,         "-"),
    PARAM("grip_i_min",      grip.grip_current_min_a,              "A"),
    PARAM("grip_i_max",      grip.grip_current_max_a,              "A"),
    PARAM("hold_soft",       grip.hold_current_soft_a,             "A"),
    PARAM("hold_medium",     grip.hold_current_medium_a,           "A"),
    PARAM("hold_rigid",      grip.hold_current_rigid_a,            "A"),
    PARAM("homing_i",        grip.homing_current_a,                "A"),
    PARAM("homing_v",        grip.homing_speed_rad_s,              "rad/s"),
    PARAM("probe_di",        grip.compliance_probe_delta_a,        "A"),
    PARAM("soft_thr",        grip.compliance_soft_threshold,       "rad/A"),
    PARAM("rigid_thr",       grip.compliance_rigid_threshold,      "rad/A"),
    PARAM("load_thr",        contact.load_threshold,               "-"),
    PARAM("bemf_thr",        contact.bemf_ratio_threshold,         "-"),
    PARAM("conf_thr",        contact.confidence_threshold,         "-"),
    PARAM("min_close_ms",    contact.minimum_close_time_ms,        "ms"),
    PARAM("debounce_ms",     contact.contact_debounce_ms,          "ms"),
    PARAM("i_bw_hz",         control.current_bandwidth_hz,         "Hz"),
    PARAM("pll_hz",          control.pll_bandwidth_hz,             "Hz"),
    PARAM("switch_w",        control.sensorless_switch_speed_rad_s,"rad/s"),
    PARAM("align_i",         control.align_current_a,              "A"),
    PARAM("idle_i",          grip.idle_current_a,                  "A"),
    PARAM("release_i",       grip.release_current_a,               "A"),
    PARAM("allow_blind",     grip.allow_blind_moves,               "-"),
    PARAM("hold_relax_s",    grip.hold_relax_s,                    "s"),
    PARAM("hold_relax_i",    grip.hold_relax_current_a,            "A"),
};

#define PARAM_COUNT (sizeof(s_params) / sizeof(s_params[0]))

static void Command_Send(const char *s)
{
    size_t len = strlen(s);
    if (AG_HAL_UartTxFree() >= len)
    {
        AG_HAL_UartWrite((const uint8_t *) s, len);
    }
}

static float *Command_ParamPtr(command_t *c, const char *name)
{
    for (size_t i = 0; i < PARAM_COUNT; i++)
    {
        if (strcmp(s_params[i].name, name) == 0)
        {
            return (float *) ((uint8_t *) c->cfg + s_params[i].offset);
        }
    }
    return NULL;
}

static void Command_Status(command_t *c)
{
    char buf[RESP_MAX];
    fmt_t f;
    Fmt_Init(&f, buf, sizeof(buf));
    const gripper_status_t *gs = Gripper_Status(c->gripper);
    const motor_state_t    *ms = Gripper_MotorState(c->gripper);

    Fmt_Str(&f, "ok state=");        Fmt_Str(&f, Gripper_StateName(gs->state));
    Fmt_Str(&f, " motor=");          Fmt_Str(&f, Config_MotorTypeName(c->cfg->motor_type));
    Fmt_Str(&f, " homed=");          Fmt_UInt(&f, gs->homed ? 1u : 0u);
    Fmt_Str(&f, " trusted=");        Fmt_UInt(&f, gs->position_trusted ? 1u : 0u);
    Fmt_Str(&f, " finger_cmd=");     Fmt_Float(&f, gs->finger_angle_cmd_rad, 4);
    Fmt_Str(&f, " finger_est=");     Fmt_Float(&f, gs->finger_angle_est_rad, 4);
    Fmt_Str(&f, " i_target=");       Fmt_Float(&f, ms->current_target_a, 3);
    Fmt_Str(&f, " id=");             Fmt_Float(&f, ms->i_dq.x, 3);
    Fmt_Str(&f, " iq=");             Fmt_Float(&f, ms->i_dq.y, 3);
    Fmt_Str(&f, " vbus=");           Fmt_Float(&f, ms->vbus_v, 2);
    Fmt_Str(&f, " load=");           Fmt_Float(&f, ms->load.load_metric, 2);
    Fmt_Str(&f, " load_angle=");     Fmt_Float(&f, ms->load.load_angle_rad, 3);
    Fmt_Str(&f, " angle_valid=");    Fmt_UInt(&f, ms->load.load_angle_valid ? 1u : 0u);
    Fmt_Str(&f, " bemf_ratio=");     Fmt_Float(&f, ms->load.bemf_ratio, 2);
    Fmt_Str(&f, " obs_lock=");       Fmt_UInt(&f, ms->observer_locked ? 1u : 0u);
    Fmt_Str(&f, " object=");         Fmt_Str(&f, Compliance_ClassName(gs->object_class));
    Fmt_Str(&f, " compliance=");     Fmt_Float(&f, gs->compliance.relative_compliance, 4);
    Fmt_Str(&f, " hold_i=");         Fmt_Float(&f, gs->hold_current_a, 3);
    Fmt_Str(&f, " force_src=");      Fmt_UInt(&f, (uint32_t) gs->force.source);
    Fmt_Str(&f, " force_n=");        Fmt_Float(&f, gs->force.estimated_force_n, 2);
    Fmt_Str(&f, " rel_load=");       Fmt_Float(&f, gs->force.relative_load, 2);
    Fmt_Str(&f, " faults=");         Fmt_Hex(&f, gs->faults);
    Fmt_Str(&f, " cap=");            Fmt_Float(&f, Motor_CurrentCap(c->gripper->motor), 3);
    Fmt_Str(&f, " msg=\"");          Fmt_Str(&f, gs->message ? gs->message : ""); Fmt_Str(&f, "\"");

    uint32_t unknowns = 0u;
    Config_Validate(c->cfg, &unknowns);
    if (unknowns != 0u)
    {
        Fmt_Str(&f, " unknown=");
        bool first = true;
        for (uint32_t bit = 1u; bit <= AG_UNKNOWN_AMPLIFIER_GAIN; bit <<= 1)
        {
            if (unknowns & bit)
            {
                if (!first) { Fmt_Char(&f, '|'); }
                Fmt_Str(&f, Config_UnknownName((ag_unknown_t) bit));
                first = false;
            }
        }
    }
    Fmt_Char(&f, '\n');
    Command_Send(buf);
}

static void Command_Faults(command_t *c)
{
    char buf[RESP_MAX];
    fmt_t f;
    Fmt_Init(&f, buf, sizeof(buf));
    uint32_t flags = Fault_Get();
    Fmt_Str(&f, "ok faults=");
    Fmt_Hex(&f, flags);
    for (uint32_t bit = 1u; bit != 0u && bit <= AG_FAULT_ADC_TIMEOUT; bit <<= 1)
    {
        if (flags & bit)
        {
            Fmt_Char(&f, ' ');
            Fmt_Str(&f, Fault_Name(bit));
        }
    }
    Fmt_Str(&f, " count=");
    Fmt_UInt(&f, Fault_Count());
    Fmt_Char(&f, '\n');
    Command_Send(buf);
    (void) c;
}

static void Command_Params(command_t *c)
{
    for (size_t i = 0; i < PARAM_COUNT; i++)
    {
        char buf[96];
        fmt_t f;
        Fmt_Init(&f, buf, sizeof(buf));
        Fmt_Str(&f, s_params[i].name);
        Fmt_Char(&f, '=');
        Fmt_Float(&f, *(float *) ((uint8_t *) c->cfg + s_params[i].offset), 5);
        Fmt_Char(&f, ' ');
        Fmt_Str(&f, s_params[i].unit);
        Fmt_Char(&f, '\n');
        Command_Send(buf);
    }
}

static void Command_Help(void)
{
    Command_Send("ok commands: enable disable home open close hold release status faults clear_fault ident\n"
                 "   set_current <A> set_torque <Nm> set_speed <rad/s> set_force <N> telemetry on|off|header\n"
                 "   set <param> <value> get <param> params verify_motor verify_geometry enc [zero|scan] ctrace [clear]\n"
                 "   learn fmap [clear] jog <rad> isr help\n");
}

static bool Command_Gripper(command_t *c, gripper_cmd_t cmd)
{
    bool ok = Gripper_Command(c->gripper, cmd);
    if (!ok && ((cmd == GRIPPER_CMD_CLOSE) || (cmd == GRIPPER_CMD_HOME)) && Gripper_SensingBlind(c->gripper, cmd))
    {
        Command_Send("err refused: at this current the contact sensing needs more speed (raise approach_v/homing_v "
                     "or lower the current); the move would run into the end unseen\n");
        return false;
    }
    Command_Send(ok ? "ok\n" : "err not allowed in this state\n");
    return ok;
}

void Command_Init(command_t *c, ag_config_t *cfg, gripper_t *gripper, telemetry_t *telemetry)
{
    memset(c, 0, sizeof(*c));
    c->cfg       = cfg;
    c->gripper   = gripper;
    c->telemetry = telemetry;
}

static ref_angle_t *s_ref;

void Command_SetRef(command_t *c, ref_angle_t *ref)
{
    (void) c;
    s_ref = ref;
}

/* enc: reference encoder report. enc zero: declare the rotor at rest in the field with no load. */
static bool Command_EncScan(command_t *c)
{
    if (Gripper_Status(c->gripper)->state != GRIPPER_DISABLED)
    {
        Command_Send("err disable the stage first (the scan blocks for tens of milliseconds)\n");
        return false;
    }
    char buf[RESP_MAX];
    size_t n = AG_HAL_RefAngleDiag(buf, sizeof(buf));
    Command_Send("ok enc scan: ");
    Command_Send((n > 0u) ? buf : "not available on this port");
    Command_Send("\n");
    return true;
}

static bool Command_Enc(bool zero)
{
    if (s_ref == NULL)
    {
        Command_Send("err no reference encoder support in this build\n");
        return false;
    }
    uint32_t st = AG_HAL_RefAngleStatus();
    if (zero)
    {
        if (!RefAngle_Zero(s_ref))
        {
            Command_Send("err encoder not reading\n");
            return false;
        }
    }
    char buf[RESP_MAX];
    fmt_t f;
    Fmt_Init(&f, buf, sizeof(buf));
    Fmt_Str(&f, "ok enc present=");  Fmt_UInt(&f, (st & AG_HAL_REF_PRESENT) ? 1u : 0u);
    Fmt_Str(&f, " magnet=");         Fmt_Str(&f, (st & AG_HAL_REF_MAGNET_OK) ? "ok" : ((st & AG_HAL_REF_MAGNET_WEAK) ? "weak" : ((st & AG_HAL_REF_MAGNET_STRONG) ? "strong" : "none")));
    Fmt_Str(&f, " raw_rad=");        Fmt_Float(&f, s_ref->raw_rad, 4);
    Fmt_Str(&f, " enc_rad=");        Fmt_Float(&f, s_ref->enc_rad, 4);
    Fmt_Str(&f, " enc_vel=");        Fmt_Float(&f, s_ref->enc_vel_rad_s, 3);
    Fmt_Str(&f, " zeroed=");         Fmt_UInt(&f, s_ref->zeroed ? 1u : 0u);
    Fmt_Str(&f, " dir=");            Fmt_Str(&f, s_ref->dir_known ? ((s_ref->dir > 0.0f) ? "+1" : "-1") : "unknown");
    Fmt_Str(&f, " delta_true=");     Fmt_Float(&f, s_ref->delta_true_rad, 3);
    Fmt_Str(&f, " reads_ok=");       Fmt_UInt(&f, s_ref->reads_ok);
    Fmt_Str(&f, " reads_failed=");   Fmt_UInt(&f, s_ref->reads_failed);
    Fmt_Char(&f, '\n');
    Command_Send(buf);
    return true;
}

void Command_Execute(command_t *c, const char *input)
{
    char line[COMMAND_LINE_MAX];
    strncpy(line, input, sizeof(line) - 1u);
    line[sizeof(line) - 1u] = '\0';

    /* Tokenize on spaces (up to 4 tokens). */
    char *argv[4] = { NULL, NULL, NULL, NULL };
    int argc = 0;
    char *p = line;
    while (*p != '\0' && argc < 4)
    {
        while (*p == ' ' || *p == '\t') { p++; }
        if (*p == '\0') { break; }
        argv[argc++] = p;
        while (*p != '\0' && *p != ' ' && *p != '\t') { p++; }
        if (*p != '\0') { *p++ = '\0'; }
    }
    if (argc == 0)
    {
        return;
    }
    const char *cmd = argv[0];
    bool ok = true;

    if (strcmp(cmd, "enable") == 0)            { ok = Command_Gripper(c, GRIPPER_CMD_ENABLE); }
    else if (strcmp(cmd, "disable") == 0)      { ok = Command_Gripper(c, GRIPPER_CMD_DISABLE); }
    else if (strcmp(cmd, "home") == 0)         { ok = Command_Gripper(c, GRIPPER_CMD_HOME); }
    else if (strcmp(cmd, "open") == 0)         { ok = Command_Gripper(c, GRIPPER_CMD_OPEN); }
    else if (strcmp(cmd, "close") == 0)        { ok = Command_Gripper(c, GRIPPER_CMD_CLOSE); }
    else if (strcmp(cmd, "hold") == 0)         { ok = Command_Gripper(c, GRIPPER_CMD_HOLD); }
    else if (strcmp(cmd, "release") == 0)      { ok = Command_Gripper(c, GRIPPER_CMD_RELEASE); }
    else if (strcmp(cmd, "clear_fault") == 0)  { ok = Command_Gripper(c, GRIPPER_CMD_CLEAR_FAULT); }
    else if (strcmp(cmd, "ident") == 0)        { ok = Command_Gripper(c, GRIPPER_CMD_IDENT); }
    else if (strcmp(cmd, "status") == 0)       { Command_Status(c); }
    else if (strcmp(cmd, "faults") == 0)       { Command_Faults(c); }
    else if (strcmp(cmd, "params") == 0)       { Command_Params(c); Command_Send("ok\n"); }
    else if (strcmp(cmd, "help") == 0)         { Command_Help(); }
    else if (strcmp(cmd, "ctrace") == 0)
    {
        /* Contact traces held for tools/contact_dump.py; `ctrace clear` frees the slots. */
        if ((argc >= 2) && (strcmp(argv[1], "clear") == 0)) { ContactTrace_Clear(); }
        char buf[64];
        fmt_t f;
        Fmt_Init(&f, buf, sizeof(buf));
        Fmt_Str(&f, "ok ctrace used=");  Fmt_UInt(&f, g_contact_trace.used);
        Fmt_Str(&f, " of ");             Fmt_UInt(&f, CTRACE_SLOTS);
        Fmt_Char(&f, '\n');
        Command_Send(buf);
    }
    else if (strcmp(cmd, "isr") == 0)
    {
        /* Run time of the current-loop interrupt: when it returned after its trigger, last and longest since
         * the previous `isr`, and how often it ran into the next period. */
        float last_us = 0.0f, max_us = 0.0f;
        uint32_t overruns = 0u;
        AG_HAL_IsrTime(&last_us, &max_us, &overruns, true);
        char buf[120];
        fmt_t f;
        Fmt_Init(&f, buf, sizeof(buf));
        Fmt_Str(&f, "ok isr last_us=");  Fmt_Float(&f, last_us, 1);
        Fmt_Str(&f, " max_us=");         Fmt_Float(&f, max_us, 1);
        Fmt_Str(&f, " period_us=");      Fmt_Float(&f, 1.0e6f / (float) c->cfg->rates.pwm_frequency_hz, 1);
        Fmt_Str(&f, " overruns=");       Fmt_UInt(&f, overruns);
        Fmt_Char(&f, '\n');
        Command_Send(buf);
    }
    else if (strcmp(cmd, "jog") == 0)
    {
        /* jog <motor rad>: move the jaw that far (positive closes) and call the new place home. */
        float rad = 0.0f;
        if ((argc >= 2) && Fmt_ParseFloat(argv[1], &rad) && Gripper_Jog(c->gripper, rad))
        {
            Command_Send("ok jog: moving, the new place is home\n");
        }
        else
        {
            ok = false;
            Command_Send("err jog <motor rad>: only while open, not zero, at most 1.5 x the travel\n");
        }
    }
    else if (strcmp(cmd, "learn") == 0)
    {
        /* Friction map: the next close runs to the end with the jaws empty, learns what the load angle reads
         * along the travel, and opens again. */
        if (Gripper_RequestLearn(c->gripper)) { Command_Send("ok the next close learns the mechanism: keep the jaws empty\n"); }
        else { ok = false; Command_Send("err learn: only while open, with the map switched on (set fmap 1)\n"); }
    }
    else if (strcmp(cmd, "fmap") == 0)
    {
        /* What the friction map holds; `fmap clear` forgets it. */
        motor_t *m = c->gripper->motor;
        if ((argc >= 2) && (strcmp(argv[1], "clear") == 0)) { Motor_FrictionMapClear(m); }
        const friction_map_t *fm = &m->fmap;
        float lo = 0.0f, hi = 0.0f, sum = 0.0f;
        if (fm->valid)
        {
            lo = hi = 0.001f * (float) fm->base_mrad[fm->first];
            for (int32_t k = fm->first; k <= fm->last; k++)
            {
                float v = 0.001f * (float) fm->base_mrad[k];
                lo = AG_Min(lo, v); hi = AG_Max(hi, v); sum += v;
            }
        }
        char buf[200];
        fmt_t f;
        Fmt_Init(&f, buf, sizeof(buf));
        Fmt_Str(&f, "ok fmap on=");      Fmt_UInt(&f, (c->cfg->grip.friction_map_enabled != 0.0f) ? 1u : 0u);
        Fmt_Str(&f, " auto=");           Fmt_UInt(&f, (c->cfg->grip.friction_map_auto_learn != 0.0f) ? 1u : 0u);
        Fmt_Str(&f, " valid=");          Fmt_UInt(&f, fm->valid ? 1u : 0u);
        Fmt_Str(&f, " learning=");       Fmt_UInt(&f, fm->learning ? 1u : 0u);
        if (fm->valid)
        {
            Fmt_Str(&f, " bins=");       Fmt_UInt(&f, fm->learned);
            Fmt_Str(&f, " bin_rad=");    Fmt_Float(&f, fm->bin_rad, 4);
            Fmt_Str(&f, " from_rad=");   Fmt_Float(&f, (float) fm->first * fm->bin_rad, 2);
            Fmt_Str(&f, " to_rad=");     Fmt_Float(&f, (float) (fm->last + 1) * fm->bin_rad, 2);
            Fmt_Str(&f, " min=");        Fmt_Float(&f, lo, 3);
            Fmt_Str(&f, " mean=");       Fmt_Float(&f, sum / (float) (fm->last - fm->first + 1), 3);
            Fmt_Str(&f, " max=");        Fmt_Float(&f, hi, 3);
        }
        Fmt_Char(&f, '\n');
        Command_Send(buf);
    }
    else if ((strcmp(cmd, "enc") == 0) && (argc >= 2) && (strcmp(argv[1], "scan") == 0)) { ok = Command_EncScan(c); }
    else if (strcmp(cmd, "enc") == 0)          { ok = Command_Enc((argc >= 2) && (strcmp(argv[1], "zero") == 0)); }
    else if (strcmp(cmd, "verify_motor") == 0)
    {
        c->cfg->motor.params_verified = true;
        Config_Derive(c->cfg);
        Command_Send("ok motor parameters marked verified\n");
    }
    else if (strcmp(cmd, "verify_geometry") == 0)
    {
        c->cfg->mechanics.geometry_verified = true;
        Command_Send("ok mechanics marked verified\n");
    }
    else if (strcmp(cmd, "telemetry") == 0 && argc >= 2)
    {
        if (strcmp(argv[1], "on") == 0)          { Telemetry_Enable(c->telemetry, true);  Command_Send("ok\n"); }
        else if (strcmp(argv[1], "off") == 0)    { Telemetry_Enable(c->telemetry, false); Command_Send("ok\n"); }
        else if (strcmp(argv[1], "header") == 0) { Telemetry_RequestHeader(c->telemetry);  Command_Send("ok\n"); }
        else { ok = false; Command_Send("err telemetry on|off|header\n"); }
    }
    else if ((strcmp(cmd, "set_current") == 0 || strcmp(cmd, "set_torque") == 0 ||
              strcmp(cmd, "set_speed") == 0 || strcmp(cmd, "set_force") == 0) && argc >= 2)
    {
        float v;
        if (!Fmt_ParseFloat(argv[1], &v))
        {
            ok = false;
            Command_Send("err bad number\n");
        }
        else
        {
            if (strcmp(cmd, "set_current") == 0)     { ok = Gripper_SetCurrent(c->gripper, v); }
            else if (strcmp(cmd, "set_torque") == 0) { ok = Gripper_SetTorque(c->gripper, v); }
            else if (strcmp(cmd, "set_speed") == 0)  { ok = Gripper_SetSpeed(c->gripper, v); }
            else
            {
                if (!LoadEstimator_ForceMeaningful(c->cfg))
                {
                    ok = false;
                    Command_Send("err force estimate not meaningful (verify Kt and geometry); use set_current\n");
                }
                else
                {
                    ok = Gripper_SetForce(c->gripper, v);
                }
            }
            if (ok) { Command_Send("ok\n"); }
            else if (strcmp(cmd, "set_force") != 0) { Command_Send("err out of range or constant unknown\n"); }
        }
    }
    else if (strcmp(cmd, "get") == 0 && argc >= 2)
    {
        float *ptr = Command_ParamPtr(c, argv[1]);
        if (ptr == NULL) { ok = false; Command_Send("err unknown param\n"); }
        else
        {
            char buf[64];
            fmt_t f;
            Fmt_Init(&f, buf, sizeof(buf));
            Fmt_Str(&f, "ok ");
            Fmt_Str(&f, argv[1]);
            Fmt_Char(&f, '=');
            Fmt_Float(&f, *ptr, 5);
            Fmt_Char(&f, '\n');
            Command_Send(buf);
        }
    }
    else if (strcmp(cmd, "set") == 0 && argc >= 3)
    {
        float *ptr = Command_ParamPtr(c, argv[1]);
        float v;
        if (ptr == NULL)                        { ok = false; Command_Send("err unknown param\n"); }
        else if (!Fmt_ParseFloat(argv[2], &v))  { ok = false; Command_Send("err bad number\n"); }
        else if (Gripper_Status(c->gripper)->state != GRIPPER_DISABLED &&
                 (strcmp(argv[1], "motor_r") == 0 || strcmp(argv[1], "motor_l") == 0 ||
                  strcmp(argv[1], "shunt_ohm") == 0 || strcmp(argv[1], "amp_gain") == 0 ||
                  strcmp(argv[1], "amp_offset") == 0))
        {
            ok = false;
            Command_Send("err disable first (parameter affects the current loop / scaling)\n");
        }
        else
        {
            *ptr = v;
            if (strcmp(argv[1], "motor_r") == 0 || strcmp(argv[1], "motor_l") == 0 || strcmp(argv[1], "i_bw_hz") == 0)
            {
                c->cfg->control.current_kp = 0.0f;
                c->cfg->control.current_ki = 0.0f;
            }
            if (strcmp(argv[1], "motor_kt") == 0)
            {
                c->cfg->motor.flux_linkage_wb = 0.0f;
                c->cfg->control.observer_gamma = 0.0f;
            }
            Config_Derive(c->cfg);
            uint32_t unknowns;
            if (Config_Validate(c->cfg, &unknowns) != 0u)
            {
                Command_Send("ok (warning: configuration validation reports a problem; check limits)\n");
            }
            else
            {
                Command_Send("ok\n");
            }
        }
    }
    else
    {
        ok = false;
        Command_Send("err unknown command (try help)\n");
    }

    if (ok) { c->commands_ok++; } else { c->commands_err++; }
}

void Command_Poll(command_t *c)
{
    uint8_t byte;
    while (AG_HAL_UartRead(&byte, 1u) == 1u)
    {
        if (byte == '\r' || byte == '\n')
        {
            if (c->len > 0u)
            {
                c->line[c->len] = '\0';
                Command_Execute(c, c->line);
                c->len = 0u;
            }
        }
        else if (byte == 0x08 || byte == 0x7F)
        {
            if (c->len > 0u) { c->len--; }
        }
        else if (c->len + 1u < sizeof(c->line))
        {
            c->line[c->len++] = (char) byte;
        }
        else
        {
            c->len = 0u; /* overflow: drop the line */
        }
    }
}
