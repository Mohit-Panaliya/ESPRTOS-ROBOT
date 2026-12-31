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

void esprtos_init(esprtos_t *core, const esprtos_config_t *cfg)
{
    memset(core, 0, sizeof(*core));
    if (cfg != NULL) {
        core->cfg = *cfg;
    } else {
        esprtos_default_config(&core->cfg);
    }
    core->mode = ESPRTOS_BENCH; /* safe start: no watchdog fault, low-risk */
    core->fault = ESPRTOS_FAULT_NONE;
    core->hb_armed = true;      /* protected even before the phone sends h<> */
    core->out.mode = core->mode;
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
    case 'f':
        if (line[1] != '\0') { emit(tx, tx_ctx, "e1"); return; }
        emit(tx, tx_ctx, "fESPRTOS_V1:v:i:s:b:wf:wb:lf:j100:");
        return;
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
        core->last_inputs.battery_v > 1.0f &&
        core->last_inputs.battery_v <= core->cfg.volt_fault) {
        enter_fault(core, ESPRTOS_FAULT_LOWVOLT, now_ms, tx, tx_ctx);
    }
    if (core->mode != ESPRTOS_FAULT && motion_mode(core->mode) &&
        core->inputs_valid && core->last_inputs.bumper) {
        enter_fault(core, ESPRTOS_FAULT_BUMPER, now_ms, tx, tx_ctx);
    }
    if (core->mode != ESPRTOS_FAULT && motion_mode(core->mode) && core->hb_armed &&
        (uint32_t)(now_ms - core->last_heartbeat_ms) > core->cfg.heartbeat_timeout_ms) {
        enter_fault(core, ESPRTOS_FAULT_WATCHDOG, now_ms, tx, tx_ctx);
    }

    /* --- motor shaping: cap -> sonar interlock -> slew --- */
    cap_pct = core->cfg.speed_cap_pct;
    if (core->inputs_valid && core->last_inputs.battery_v > 1.0f &&
        core->last_inputs.battery_v <= core->cfg.volt_slow && cap_pct > 30) {
        cap_pct = 30;
    }
    des_l = core->motor_tgt_l * cap_pct / 100;
    des_r = core->motor_tgt_r * cap_pct / 100;
    if (core->inputs_valid && core->last_inputs.sonar_cm > 0 &&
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
