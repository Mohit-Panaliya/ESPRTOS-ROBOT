/*
 * ESPRTOS core implementation. See esprtos.h and docs/PROTOCOL.md.
 * Pure C99: no dynamic allocation, no OS headers, no libc beyond string/stdio
 * formatting helpers that exist identically on host and ESP-IDF (newlib).
 */
#include "esprtos.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void emit(esprtos_tx_fn tx, void *ctx, const char *line)
{
    if (tx != NULL) {
        tx(ctx, line);
    }
}

const char *esprtos_mode_name(esprtos_mode_t mode)
{
    switch (mode) {
    case ESPRTOS_BOOT:     return "boot";
    case ESPRTOS_BENCH:    return "bench";
    case ESPRTOS_TELEOP:   return "teleop";
    case ESPRTOS_RECORD:   return "record";
    case ESPRTOS_AUTOPILOT:return "autopilot";
    case ESPRTOS_FAULT:    return "fault";
    default:               return "?";
    }
}

void esprtos_default_config(esprtos_config_t *cfg)
{
    static const int32_t jmin[ESPRTOS_JOINTS] = { -1600, -900, -1500, -1200, 0 };
    static const int32_t jmax[ESPRTOS_JOINTS] = {  1600,  900,  1500,  1200, 1000 };
    int i;
    memset(cfg, 0, sizeof(*cfg));
    cfg->heartbeat_timeout_ms = 500;
    cfg->motor_slew_per_sec = 1500;
    cfg->arm_slew_tenths_per_sec = 1200;
    for (i = 0; i < ESPRTOS_JOINTS; i++) {
        cfg->joint_min_tenths[i] = jmin[i];
        cfg->joint_max_tenths[i] = jmax[i];
    }
    cfg->volt_warn = 10.2f;
    cfg->volt_slow = 9.9f;
    cfg->volt_fault = 9.6f;
    cfg->sonar_stop_cm = 15;
    cfg->speed_cap_pct = 100;
}

static const char *body_name(uint8_t body)
{
    switch (body) {
    case ESPRTOS_BODY_BENCH:      return "bench";
    case ESPRTOS_BODY_ROVER_ONLY: return "rover_only";
    case ESPRTOS_BODY_ROVER_ARM:  return "rover_arm";
    case ESPRTOS_BODY_ARM_ONLY:   return "arm_only";
    default:                      return "?";
    }
}

static void volts_for_cells(int32_t cells, int32_t *warn, int32_t *slow, int32_t *fault)
{
    *warn = cells * 34;  /* deci-volts: 3S -> 10.2 V */
    *slow = cells * 33;  /* 3S -> 9.9 V */
    *fault = cells * 32; /* 3S -> 9.6 V */
}

/* Body-dependent defaults: parts population, arm, joint limits, battery
 * thresholds. Preserves identity and runtime tunables (hb/speed/slew). */
static void apply_body_defaults(esprtos_profile_t *p, uint8_t body)
{
    static const int32_t jmin[ESPRTOS_JOINTS] = { -1600, -900, -1500, -1200, 0 };
    static const int32_t jmax[ESPRTOS_JOINTS] = {  1600,  900,  1500,  1200, 1000 };
    int i;
    p->body = body;
    p->has_voltage = 1;
    p->has_indicators = 1;
    p->has_sonar = 1;
    p->has_bumper = 1;
    p->has_leds = 1;
    p->has_encoders = 1;
    p->has_arm = 1;
    p->has_gripper = 1;
    p->joint_feedback = 0; /* v1 estimated; STS3215 builds set 1 */
    p->arm_joints = ESPRTOS_JOINTS;
    switch (body) {
    case ESPRTOS_BODY_ROVER_ONLY:
        p->has_arm = 0; p->has_gripper = 0; p->arm_joints = 0;
        break;
    case ESPRTOS_BODY_ARM_ONLY:
        p->has_encoders = 0; p->has_bumper = 0;
        break;
    default:
        break;
    }
    for (i = 0; i < ESPRTOS_JOINTS; i++) {
        if (p->has_arm) {
            p->joint_min_tenths[i] = jmin[i];
            p->joint_max_tenths[i] = jmax[i];
        } else {
            p->joint_min_tenths[i] = 0;
            p->joint_max_tenths[i] = 0;
        }
    }
    p->batt_cells = 3;
    volts_for_cells(3, &p->volt_warn_dv, &p->volt_slow_dv, &p->volt_fault_dv);
}

static void profile_factory(esprtos_profile_t *p, const esprtos_config_t *cfg, uint8_t body)
{
    static const char *names[] = { "ESPRTOS-BENCH", "ESPRTOS-ROVER",
                                   "ESPRTOS-ROVER-ARM", "ESPRTOS-ARM" };
    memset(p, 0, sizeof(*p));
    p->magic = ESPRTOS_PROFILE_MAGIC;
    p->version = ESPRTOS_PROFILE_VERSION;
    strncpy(p->name, names[body & 3], sizeof(p->name) - 1);
    strncpy(p->device_id, "ESPRTOS001", sizeof(p->device_id) - 1);
    p->hb_timeout_ms = (int32_t)cfg->heartbeat_timeout_ms;
    p->speed_cap_pct = cfg->speed_cap_pct;
    p->motor_slew = cfg->motor_slew_per_sec;
    p->arm_slew = cfg->arm_slew_tenths_per_sec;
    p->sonar_stop_cm = cfg->sonar_stop_cm;
    apply_body_defaults(p, body);
}

/* Mirror profile runtime values into the working config used by tick. */
static void apply_profile_to_cfg(esprtos_t *core)
{
    int i;
    core->cfg.heartbeat_timeout_ms = (uint32_t)core->profile.hb_timeout_ms;
    core->cfg.speed_cap_pct = core->profile.speed_cap_pct;
    core->cfg.motor_slew_per_sec = core->profile.motor_slew;
    core->cfg.arm_slew_tenths_per_sec = core->profile.arm_slew;
    core->cfg.sonar_stop_cm = core->profile.sonar_stop_cm;
    core->cfg.volt_warn = core->profile.volt_warn_dv / 10.0f;
    core->cfg.volt_slow = core->profile.volt_slow_dv / 10.0f;
    core->cfg.volt_fault = core->profile.volt_fault_dv / 10.0f;
    for (i = 0; i < ESPRTOS_JOINTS; i++) {
        core->cfg.joint_min_tenths[i] = core->profile.joint_min_tenths[i];
        core->cfg.joint_max_tenths[i] = core->profile.joint_max_tenths[i];
    }
    core->hb_armed = true;
}

static void profile_persist(esprtos_t *core)
{
    if (core->store_save != NULL) {
        core->store_save(core->store_ctx, &core->profile);
    }
}

void esprtos_init_ex(esprtos_t *core, const esprtos_config_t *cfg,
                     const esprtos_profile_t *profile,
                     esprtos_store_load_fn load_fn,
                     esprtos_store_save_fn save_fn, void *store_ctx)
{
    esprtos_profile_t prof;
    bool have = false;
    memset(core, 0, sizeof(*core));
    if (cfg != NULL) {
        core->cfg = *cfg;
    } else {
        esprtos_default_config(&core->cfg);
    }
    core->store_load = load_fn;
    core->store_save = save_fn;
    core->store_ctx = store_ctx;
    if (load_fn != NULL && load_fn(store_ctx, &prof) &&
        prof.magic == ESPRTOS_PROFILE_MAGIC &&
        prof.version == ESPRTOS_PROFILE_VERSION && prof.body <= 3) {
        have = true; /* saved device identity/config wins */
    }
    if (!have) {
        if (profile != NULL) {
            prof = *profile;
        } else {
            profile_factory(&prof, &core->cfg, ESPRTOS_BODY_ROVER_ARM);
        }
        prof.magic = ESPRTOS_PROFILE_MAGIC;
        prof.version = ESPRTOS_PROFILE_VERSION;
    }
    core->profile = prof;
    apply_profile_to_cfg(core);
    core->mode = ESPRTOS_BENCH; /* safe start: no watchdog fault, low-risk */
    core->fault = ESPRTOS_FAULT_NONE;
    core->out.mode = core->mode;
}

void esprtos_init(esprtos_t *core, const esprtos_config_t *cfg)
{
    esprtos_init_ex(core, cfg, NULL, NULL, NULL, NULL);
}

const esprtos_outputs_t *esprtos_get_outputs(const esprtos_t *core)
{
    return &core->out;
}

static void send_state(esprtos_t *core, uint32_t now_ms,
                       esprtos_tx_fn tx, void *tx_ctx)
{
    char buf[ESPRTOS_LINE_MAX + 1];
    uint32_t since_hb = core->inputs_valid || core->tick_started
        ? (uint32_t)(now_ms - core->last_heartbeat_ms) : 0;
    snprintf(buf, sizeof(buf), "t%s,%lu,%d",
             esprtos_mode_name(core->mode),
             (unsigned long)since_hb,
             (int)core->fault);
    emit(tx, tx_ctx, buf);
}

static void enter_fault(esprtos_t *core, esprtos_fault_t code,
                        uint32_t now_ms, esprtos_tx_fn tx, void *tx_ctx)
{
    int i;
    core->mode = ESPRTOS_FAULT;
    core->fault = code;
    core->motor_tgt_l = 0;
    core->motor_tgt_r = 0;
    for (i = 0; i < ESPRTOS_JOINTS; i++) {
        core->joint_tgt[i] = core->out.joints[i]; /* hold pose */
    }
    core->out.motor_l = 0;
    core->out.motor_r = 0;
    core->out.driver_enable = false;
    send_state(core, now_ms, tx, tx_ctx);
}

static bool motion_mode(esprtos_mode_t m)
{
    return m == ESPRTOS_TELEOP || m == ESPRTOS_RECORD || m == ESPRTOS_AUTOPILOT;
}

/* Parse one integer at *pp. On success advance *pp past it and return true. */
static bool parse_long(const char **pp, long *out)
{
    char *end = NULL;
    long v = strtol(*pp, &end, 10);
    if (end == *pp) {
        return false;
    }
    *out = v;
    *pp = end;
    return true;
}

static bool expect_char(const char **pp, char ch)
{
    if (**pp != ch) {
        return false;
    }
    (*pp)++;
    return true;
}

/* --- runtime configuration (Android-owned logic layer, firmware-validated) --- */

static bool cfg_get(const esprtos_t *core, const char *key, int32_t *out)
{
    const esprtos_profile_t *p = &core->profile;
    if (strcmp(key, "hb") == 0) *out = p->hb_timeout_ms;
    else if (strcmp(key, "speedcap") == 0) *out = p->speed_cap_pct;
    else if (strcmp(key, "mslew") == 0) *out = p->motor_slew;
    else if (strcmp(key, "aslew") == 0) *out = p->arm_slew;
    else if (strcmp(key, "sonarstop") == 0) *out = p->sonar_stop_cm;
    else if (strcmp(key, "voltwarn") == 0) *out = p->volt_warn_dv;
    else if (strcmp(key, "voltslow") == 0) *out = p->volt_slow_dv;
    else if (strcmp(key, "voltfault") == 0) *out = p->volt_fault_dv;
    else if (strcmp(key, "battcells") == 0) *out = p->batt_cells;
    else if (strcmp(key, "invl") == 0) *out = p->motor_invert_l;
    else if (strcmp(key, "invr") == 0) *out = p->motor_invert_r;
    else if (strcmp(key, "sonaren") == 0) *out = p->has_sonar;
    else if (strcmp(key, "bumperen") == 0) *out = p->has_bumper;
    else if (strcmp(key, "ledsen") == 0) *out = p->has_leds;
    else if (strcmp(key, "indicatoren") == 0) *out = p->has_indicators;
    else if (strcmp(key, "body") == 0) *out = p->body;
    else if (key[0] == 'j' && key[1] >= '1' && key[1] <= '5' && key[2] != '\0') {
        int idx = key[1] - '1';
        if (strcmp(key + 2, "min") == 0) *out = p->joint_min_tenths[idx];
        else if (strcmp(key + 2, "max") == 0) *out = p->joint_max_tenths[idx];
        else return false;
    } else {
        return false;
    }
    return true;
}

/* Returns 1 accepted, 0 unknown key, -1 invalid value. Mutates profile
 * only; caller syncs cfg + persists. */
static int cfg_set(esprtos_t *core, const char *key, long val)
{
    esprtos_profile_t *p = &core->profile;
    if (strcmp(key, "hb") == 0) {
        if (val < 250 || val > 5000) return -1;
        p->hb_timeout_ms = (int32_t)val;
    } else if (strcmp(key, "speedcap") == 0) {
        if (val < 10 || val > 100) return -1;
        p->speed_cap_pct = (int32_t)val;
    } else if (strcmp(key, "mslew") == 0) {
        if (val < 100 || val > 10000) return -1;
        p->motor_slew = (int32_t)val;
    } else if (strcmp(key, "aslew") == 0) {
        if (val < 50 || val > 5000) return -1;
        p->arm_slew = (int32_t)val;
    } else if (strcmp(key, "sonarstop") == 0) {
        if (val < 5 || val > 100) return -1;
        p->sonar_stop_cm = (int32_t)val;
    } else if (strcmp(key, "voltwarn") == 0) {
        if (val < 50 || val > 160 || val <= p->volt_slow_dv) return -1;
        p->volt_warn_dv = (int32_t)val;
    } else if (strcmp(key, "voltslow") == 0) {
        if (val < 50 || val > 160 || val >= p->volt_warn_dv ||
            val <= p->volt_fault_dv) return -1;
        p->volt_slow_dv = (int32_t)val;
    } else if (strcmp(key, "voltfault") == 0) {
        if (val < 50 || val > 160 || val >= p->volt_slow_dv) return -1;
        p->volt_fault_dv = (int32_t)val;
    } else if (strcmp(key, "battcells") == 0) {
        if (val < 1 || val > 6) return -1;
        p->batt_cells = (int32_t)val;
        volts_for_cells((int32_t)val, &p->volt_warn_dv,
                        &p->volt_slow_dv, &p->volt_fault_dv);
    } else if (strcmp(key, "invl") == 0) {
        if (val < 0 || val > 1) return -1;
        p->motor_invert_l = (uint8_t)val;
    } else if (strcmp(key, "invr") == 0) {
        if (val < 0 || val > 1) return -1;
        p->motor_invert_r = (uint8_t)val;
    } else if (strcmp(key, "sonaren") == 0) {
        if (val < 0 || val > 1) return -1;
        p->has_sonar = (uint8_t)val;
    } else if (strcmp(key, "bumperen") == 0) {
        if (val < 0 || val > 1) return -1;
        p->has_bumper = (uint8_t)val;
    } else if (strcmp(key, "ledsen") == 0) {
        if (val < 0 || val > 1) return -1;
        p->has_leds = (uint8_t)val;
    } else if (strcmp(key, "indicatoren") == 0) {
        if (val < 0 || val > 1) return -1;
        p->has_indicators = (uint8_t)val;
    } else if (strcmp(key, "body") == 0) {
        if (val < 0 || val > 3) return -1;
        apply_body_defaults(p, (uint8_t)val); /* preserves name/id + tunables */
    } else if (strcmp(key, "reset") == 0) {
        int32_t cells;
        if (val != 1) return -1;
        cells = p->batt_cells;
        apply_body_defaults(p, p->body);
        p->batt_cells = cells;
        volts_for_cells(cells, &p->volt_warn_dv, &p->volt_slow_dv, &p->volt_fault_dv);
        p->hb_timeout_ms = 500; p->speed_cap_pct = 100;
        p->motor_slew = 1500; p->arm_slew = 1200; p->sonar_stop_cm = 15;
        p->motor_invert_l = 0; p->motor_invert_r = 0;
    } else if (key[0] == 'j' && key[1] >= '1' && key[1] <= '5' && key[2] != '\0') {
        int idx = key[1] - '1';
        if (strcmp(key + 2, "min") == 0) {
            if (val < -2700 || val > 2700 || val >= p->joint_max_tenths[idx]) return -1;
            p->joint_min_tenths[idx] = (int32_t)val;
        } else if (strcmp(key + 2, "max") == 0) {
            if (val < -2700 || val > 2700 || val <= p->joint_min_tenths[idx]) return -1;
            if (idx == 4 && val > 1000) return -1; /* gripper range */
            p->joint_max_tenths[idx] = (int32_t)val;
        } else {
            return 0;
        }
    } else {
        return 0;
    }
    return 1;
}

static const char *const cfg_keys[] = {
    "hb", "speedcap", "mslew", "aslew", "sonarstop",
    "voltwarn", "voltslow", "voltfault", "battcells",
    "invl", "invr", "sonaren", "bumperen", "ledsen", "indicatoren",
    "j1min", "j1max", "j2min", "j2max", "j3min", "j3max",
    "j4min", "j4max", "j5min", "j5max", "body",
};

/* Handle one complete line (no newline). now_ms is the injected clock. */
static void handle_line(esprtos_t *core, const char *line, uint32_t now_ms,
                        esprtos_tx_fn tx, void *tx_ctx)
{
    const char *p;
    long a, b, c, d, e;
    int i;

    if (line[0] == '\0') {
        return;
    }

    switch (line[0]) {
    case 'c': { /* c<l>,<r> */
        p = line + 1;
        if (!parse_long(&p, &a) || !expect_char(&p, ',') ||
            !parse_long(&p, &b) || *p != '\0') {
            emit(tx, tx_ctx, "e3");
            return;
        }
        if (a < -255 || a > 255 || b < -255 || b > 255) {
            emit(tx, tx_ctx, "e3");
            return;
        }
        if (core->mode == ESPRTOS_FAULT) {
            emit(tx, tx_ctx, "e4");
            return;
        }
        core->motor_tgt_l = (int32_t)a;
        core->motor_tgt_r = (int32_t)b;
        core->last_heartbeat_ms = now_ms;
        return;
    }
    case 'a': { /* a<j1>,<j2>,<j3>,<j4>,<g> in tenths of a degree */
        long v[ESPRTOS_JOINTS];
        p = line + 1;
        if (!parse_long(&p, &v[0])) { emit(tx, tx_ctx, "e3"); return; }
        for (i = 1; i < ESPRTOS_JOINTS; i++) {
            if (!expect_char(&p, ',') || !parse_long(&p, &v[i])) {
                emit(tx, tx_ctx, "e3");
                return;
            }
        }
        if (*p != '\0') { emit(tx, tx_ctx, "e3"); return; }
        if (core->mode == ESPRTOS_FAULT || core->mode == ESPRTOS_BOOT) {
            emit(tx, tx_ctx, "e4");
            return;
        }
        if (!core->profile.has_arm) { /* body profile has no arm actuators */
            emit(tx, tx_ctx, "e4");
            return;
        }
        for (i = 0; i < ESPRTOS_JOINTS; i++) {
            if (v[i] < core->cfg.joint_min_tenths[i] ||
                v[i] > core->cfg.joint_max_tenths[i]) {
                emit(tx, tx_ctx, "e3"); /* out of range: not applied */
                return;
            }
        }
        for (i = 0; i < ESPRTOS_JOINTS; i++) {
            core->joint_tgt[i] = (int32_t)v[i];
        }
        core->last_heartbeat_ms = now_ms;
        return;
    }
    case 'i': /* i<l>,<r> 0/1 */
        p = line + 1;
        if (!parse_long(&p, &a) || !expect_char(&p, ',') ||
            !parse_long(&p, &b) || *p != '\0' ||
            (a != 0 && a != 1) || (b != 0 && b != 1)) {
            emit(tx, tx_ctx, "e3");
            return;
        }
        core->out.indicator_l = (int32_t)a;
        core->out.indicator_r = (int32_t)b;
        return;
    case 'l': /* l<f>,<b> 0..255 */
        p = line + 1;
        if (!parse_long(&p, &a) || !expect_char(&p, ',') ||
            !parse_long(&p, &b) || *p != '\0' ||
            a < 0 || a > 255 || b < 0 || b > 255) {
            emit(tx, tx_ctx, "e3");
            return;
        }
        core->out.led_front = (int32_t)a;
        core->out.led_back = (int32_t)b;
        return;
    case 's': case 'w': case 'v': case 'j': { /* report intervals, ms */
        uint32_t *iv, *due;
        p = line + 1;
        if (!parse_long(&p, &a) || *p != '\0' || a < 0 || a > 60000) {
            emit(tx, tx_ctx, "e3");
            return;
        }
        switch (line[0]) {
        case 's': iv = &core->iv_sonar_ms; due = &core->due_sonar_ms; break;
        case 'w': iv = &core->iv_wheel_ms; due = &core->due_wheel_ms; break;
        case 'v': iv = &core->iv_volt_ms;  due = &core->due_volt_ms;  break;
        default:  iv = &core->iv_joint_ms; due = &core->due_joint_ms; break;
        }
        *iv = (uint32_t)a;
        *due = now_ms + (uint32_t)a;
        return;
    }
    case 'h': { /* h<ms> heartbeat timeout */
        p = line + 1;
        if (!parse_long(&p, &a) || *p != '\0' || a <= 0 || a > 60000) {
            emit(tx, tx_ctx, "e3");
            return;
        }
        core->cfg.heartbeat_timeout_ms = (uint32_t)a;
        core->hb_armed = true;
        core->last_heartbeat_ms = now_ms;
        return;
    }
    case 'b': { /* b<ms> bumper reset — accepted; bumper fault is immediate in tick */
        p = line + 1;
        if (!parse_long(&p, &a) || *p != '\0' || a < 0 || a > 60000) {
            emit(tx, tx_ctx, "e3");
            return;
        }
        return;
    }
    case 'm': { /* mteleop | mrecord | mauto | mbench | mstop */
        const char *want = line + 1;
        /* outputs.mode/fault mirror core state immediately, not only in tick */
#define SYNC_MODE() do { core->out.mode = core->mode; core->out.fault = core->fault; } while (0)
        if (strcmp(want, "stop") == 0) {
            core->motor_tgt_l = 0;
            core->motor_tgt_r = 0;
            send_state(core, now_ms, tx, tx_ctx);
            return;
        }
        if (strcmp(want, "teleop") == 0) {
            /* Explicit clear path out of FAULT, and normal entry. */
            core->mode = ESPRTOS_TELEOP;
            core->fault = ESPRTOS_FAULT_NONE;
            core->last_heartbeat_ms = now_ms;
            SYNC_MODE();
            send_state(core, now_ms, tx, tx_ctx);
            return;
        }
        if (strcmp(want, "record") == 0) {
            if (core->mode != ESPRTOS_TELEOP) { emit(tx, tx_ctx, "e4"); return; }
            core->mode = ESPRTOS_RECORD;
            SYNC_MODE();
            send_state(core, now_ms, tx, tx_ctx);
            return;
        }
        if (strcmp(want, "auto") == 0) {
            if (core->mode != ESPRTOS_TELEOP) { emit(tx, tx_ctx, "e4"); return; }
            core->mode = ESPRTOS_AUTOPILOT;
            SYNC_MODE();
            send_state(core, now_ms, tx, tx_ctx);
            return;
        }
        if (strcmp(want, "bench") == 0) {
            if (core->mode == ESPRTOS_FAULT) { emit(tx, tx_ctx, "e4"); return; }
            core->mode = ESPRTOS_BENCH;
            core->motor_tgt_l = 0;
            core->motor_tgt_r = 0;
            SYNC_MODE();
            send_state(core, now_ms, tx, tx_ctx);
            return;
        }
        emit(tx, tx_ctx, "e1");
        (void)a; (void)b; (void)c; (void)d; (void)e;
        return;
    }
    case 'q':
        if (line[1] != '\0') { emit(tx, tx_ctx, "e1"); return; }
        send_state(core, now_ms, tx, tx_ctx);
        return;
    case 'f': { /* feature/capability query — generated from device profile */
        char buf[ESPRTOS_LINE_MAX + 1];
        size_t len;
        if (line[1] != '\0') { emit(tx, tx_ctx, "e1"); return; }
        snprintf(buf, sizeof(buf), "fESPRTOS_V1:%s:", body_name(core->profile.body));
        len = strlen(buf);
        if (core->profile.has_voltage)   strncat(buf, "v:",  sizeof(buf) - len - 1);
        if (core->profile.has_indicators) strncat(buf, "i:",  sizeof(buf) - strlen(buf) - 1);
        if (core->profile.has_sonar)     strncat(buf, "s:",  sizeof(buf) - strlen(buf) - 1);
        if (core->profile.has_bumper)    strncat(buf, "b:",  sizeof(buf) - strlen(buf) - 1);
        if (core->profile.has_encoders)  strncat(buf, "wf:", sizeof(buf) - strlen(buf) - 1);
        if (core->profile.has_leds)      strncat(buf, "lf:", sizeof(buf) - strlen(buf) - 1);
        if (core->profile.has_arm)       strncat(buf, "j100:", sizeof(buf) - strlen(buf) - 1);
        emit(tx, tx_ctx, buf);
        return;
    }
    case 'd': { /* device descriptor — the firmware's self-knowledge */
        char buf[ESPRTOS_LINE_MAX + 1];
        char parts[44] = "";
        const esprtos_profile_t *pr = &core->profile;
        if (line[1] != '\0') { emit(tx, tx_ctx, "e1"); return; }
#define APP(tok) do { if (parts[0] != '\0') strncat(parts, ",", sizeof(parts) - strlen(parts) - 1); \
                      strncat(parts, tok, sizeof(parts) - strlen(parts) - 1); } while (0)
        if (pr->has_voltage) APP("v");
        if (pr->has_indicators) APP("i");
        if (pr->has_sonar) APP("s");
        if (pr->has_bumper) APP("b");
        if (pr->has_encoders) APP("wf");
        if (pr->has_leds) APP("lf");
        if (pr->has_arm) APP("arm5");
        if (pr->has_gripper) APP("grip");
        APP(pr->joint_feedback ? "encfb1" : "encfb0");
#undef APP
        snprintf(buf, sizeof(buf), "dname=%s", pr->name); emit(tx, tx_ctx, buf);
        snprintf(buf, sizeof(buf), "did=%s", pr->device_id); emit(tx, tx_ctx, buf);
        snprintf(buf, sizeof(buf), "dbody=%s", body_name(pr->body)); emit(tx, tx_ctx, buf);
        snprintf(buf, sizeof(buf), "dver=%u", (unsigned)pr->version); emit(tx, tx_ctx, buf);
        snprintf(buf, sizeof(buf), "dparts=%s", parts); emit(tx, tx_ctx, buf);
        snprintf(buf, sizeof(buf), "dbatt=%ldS", (long)pr->batt_cells); emit(tx, tx_ctx, buf);
        snprintf(buf, sizeof(buf), "djoints=%u", (unsigned)pr->arm_joints); emit(tx, tx_ctx, buf);
        return;
    }
    case 'g': { /* get runtime config: 'g' = all keys, 'g<key>' = one */
        char buf[ESPRTOS_LINE_MAX + 1];
        int i;
        if (line[1] == '\0') {
            for (i = 0; i < (int)(sizeof(cfg_keys) / sizeof(cfg_keys[0])); i++) {
                int32_t v;
                if (cfg_get(core, cfg_keys[i], &v)) {
                    snprintf(buf, sizeof(buf), "k%s=%ld", cfg_keys[i], (long)v);
                    emit(tx, tx_ctx, buf);
                }
            }
            return;
        }
        {
            int32_t v;
            if (cfg_get(core, line + 1, &v)) {
                snprintf(buf, sizeof(buf), "k%s=%ld", line + 1, (long)v);
                emit(tx, tx_ctx, buf);
            } else {
                emit(tx, tx_ctx, "e5");
            }
        }
        return;
    }
    case 'k': { /* set runtime config: k<name>=<value> (validated + persisted) */
        char buf[ESPRTOS_LINE_MAX + 1];
        char key[24];
        const char *eq = strchr(line + 1, '=');
        const char *vp;
        long val;
        int r;
        size_t klen;
        if (eq == NULL) { emit(tx, tx_ctx, "e3"); return; }
        klen = (size_t)(eq - (line + 1));
        if (klen == 0 || klen >= sizeof(key)) { emit(tx, tx_ctx, "e3"); return; }
        memcpy(key, line + 1, klen);
        key[klen] = '\0';
        vp = eq + 1;
        if (!parse_long(&vp, &val) || *vp != '\0') { emit(tx, tx_ctx, "e3"); return; }
        r = cfg_set(core, key, val);
        if (r == 1) {
            apply_profile_to_cfg(core);
            profile_persist(core);
            snprintf(buf, sizeof(buf), "k%s=%ld", key, val);
            emit(tx, tx_ctx, buf);
        } else if (r == 0) {
            emit(tx, tx_ctx, "e5");
        } else {
            emit(tx, tx_ctx, "e3");
        }
        return;
    }
    default:
        emit(tx, tx_ctx, "e1");
        return;
    }
}

void esprtos_feed(esprtos_t *core, const char *data, size_t len,
                  uint32_t now_ms, esprtos_tx_fn tx, void *tx_ctx)
{
    size_t i;
    for (i = 0; i < len; i++) {
        char ch = data[i];
        if (ch == '\n') {
            if (core->line_overflow) {
                emit(tx, tx_ctx, "e2");
            } else {
                core->line[core->line_len] = '\0';
                handle_line(core, core->line, now_ms, tx, tx_ctx);
            }
            core->line_len = 0;
            core->line_overflow = false;
        } else if (ch == '\r') {
            /* tolerate CRLF */
        } else if (!core->line_overflow) {
            if (core->line_len >= ESPRTOS_LINE_MAX) {
                core->line_overflow = true;
            } else {
                core->line[core->line_len++] = ch;
            }
        }
    }
}

static int32_t slew_toward(int32_t cur, int32_t target, int32_t max_delta)
{
    if (target > cur + max_delta) {
        return cur + max_delta;
    }
    if (target < cur - max_delta) {
        return cur - max_delta;
    }
    return target;
}

void esprtos_tick(esprtos_t *core, const esprtos_inputs_t *inputs,
                  uint32_t now_ms, esprtos_tx_fn tx, void *tx_ctx)
{
    uint32_t dt = 0;
    int32_t cap_pct;
    int32_t des_l, des_r;
    int i;
    char buf[ESPRTOS_LINE_MAX + 1];

    if (inputs != NULL) {
        core->last_inputs = *inputs;
        core->inputs_valid = true;
    }
    if (!core->tick_started) {
        core->tick_started = true;
        core->last_heartbeat_ms = now_ms;
        dt = 20; /* nominal first step */
    } else {
        dt = now_ms - core->last_tick_ms;
    }
    core->last_tick_ms = now_ms;
    if (dt > 1000) {
        dt = 1000;
    }

    /* --- safety faults (highest priority, before any output shaping) --- */
    if (core->mode != ESPRTOS_FAULT && core->inputs_valid &&
        core->profile.has_voltage &&
        core->last_inputs.battery_v > 1.0f &&
        core->last_inputs.battery_v <= core->cfg.volt_fault) {
        enter_fault(core, ESPRTOS_FAULT_LOWVOLT, now_ms, tx, tx_ctx);
    }
    if (core->mode != ESPRTOS_FAULT && motion_mode(core->mode) &&
        core->inputs_valid && core->profile.has_bumper && core->last_inputs.bumper) {
        enter_fault(core, ESPRTOS_FAULT_BUMPER, now_ms, tx, tx_ctx);
    }
    if (core->mode != ESPRTOS_FAULT && motion_mode(core->mode) && core->hb_armed &&
        (uint32_t)(now_ms - core->last_heartbeat_ms) > core->cfg.heartbeat_timeout_ms) {
        enter_fault(core, ESPRTOS_FAULT_WATCHDOG, now_ms, tx, tx_ctx);
    }

    /* --- motor shaping: cap -> sonar interlock -> slew --- */
    cap_pct = core->cfg.speed_cap_pct;
    if (core->inputs_valid && core->profile.has_voltage &&
        core->last_inputs.battery_v > 1.0f &&
        core->last_inputs.battery_v <= core->cfg.volt_slow && cap_pct > 30) {
        cap_pct = 30;
    }
    des_l = core->motor_tgt_l * cap_pct / 100;
    des_r = core->motor_tgt_r * cap_pct / 100;
    if (core->profile.body == ESPRTOS_BODY_ARM_ONLY) { des_l = 0; des_r = 0; }
    if (core->profile.motor_invert_l) { des_l = -des_l; }
    if (core->profile.motor_invert_r) { des_r = -des_r; }
    if (core->profile.has_sonar && core->inputs_valid && core->last_inputs.sonar_cm > 0 &&
        core->last_inputs.sonar_cm < core->cfg.sonar_stop_cm) {
        if (des_l > 0) { des_l = 0; }
        if (des_r > 0) { des_r = 0; }
    }

    if (core->mode == ESPRTOS_FAULT) {
        core->out.motor_l = 0;
        core->out.motor_r = 0;
        core->out.driver_enable = false;
    } else {
        int32_t md = (int32_t)((int64_t)core->cfg.motor_slew_per_sec * (int64_t)dt / 1000);
        if (md < 1 && dt > 0) { md = 1; }
        core->out.motor_l = slew_toward(core->out.motor_l, des_l, md);
        core->out.motor_r = slew_toward(core->out.motor_r, des_r, md);
        core->out.driver_enable = true;
    }

    /* --- arm shaping: slew toward targets (hold pose in FAULT) --- */
    {
        int32_t ad = (int32_t)((int64_t)core->cfg.arm_slew_tenths_per_sec * (int64_t)dt / 1000);
        if (ad < 1 && dt > 0) { ad = 1; }
        for (i = 0; i < ESPRTOS_JOINTS; i++) {
            int32_t tgt = (core->mode == ESPRTOS_FAULT)
                ? core->out.joints[i] : core->joint_tgt[i];
            core->out.joints[i] = slew_toward(core->out.joints[i], tgt, ad);
        }
    }
    core->out.mode = core->mode;
    core->out.fault = core->fault;

    /* --- telemetry (only with sensor snapshot) --- */
    if (!core->inputs_valid) {
        return;
    }
    if (core->iv_volt_ms > 0 && (int32_t)(now_ms - core->due_volt_ms) >= 0) {
        snprintf(buf, sizeof(buf), "v%.2f", (double)core->last_inputs.battery_v);
        emit(tx, tx_ctx, buf);
        core->due_volt_ms = now_ms + core->iv_volt_ms;
    }
    if (core->iv_wheel_ms > 0 && (int32_t)(now_ms - core->due_wheel_ms) >= 0) {
        snprintf(buf, sizeof(buf), "w%ld,%ld",
                 (long)core->last_inputs.wheel_l_rpm,
                 (long)core->last_inputs.wheel_r_rpm);
        emit(tx, tx_ctx, buf);
        core->due_wheel_ms = now_ms + core->iv_wheel_ms;
    }
    if (core->iv_sonar_ms > 0 && (int32_t)(now_ms - core->due_sonar_ms) >= 0) {
        snprintf(buf, sizeof(buf), "s%ld", (long)core->last_inputs.sonar_cm);
        emit(tx, tx_ctx, buf);
        core->due_sonar_ms = now_ms + core->iv_sonar_ms;
    }
    if (core->iv_joint_ms > 0 && (int32_t)(now_ms - core->due_joint_ms) >= 0) {
        const int32_t *jv = core->last_inputs.joint_feedback_valid
            ? core->last_inputs.joints_fb : core->out.joints;
        snprintf(buf, sizeof(buf), "j%ld,%ld,%ld,%ld,%ld,%c",
                 (long)jv[0], (long)jv[1], (long)jv[2], (long)jv[3], (long)jv[4],
                 core->last_inputs.joint_feedback_valid ? 'f' : 'e');
        emit(tx, tx_ctx, buf);
        core->due_joint_ms = now_ms + core->iv_joint_ms;
    }
}
