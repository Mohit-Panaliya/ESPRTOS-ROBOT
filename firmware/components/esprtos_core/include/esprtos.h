/*
 * ESPRTOS core — portable C99 control/protocol core.
 *
 * No ESP-IDF, Arduino, or OS dependencies: the identical source compiles
 * for ESP32-S3 (ESP-IDF component) and for the host virtual-environment
 * simulator (firmware/host_sim). All timing is injected by the caller
 * (now_ms), which makes watchdog/slew behaviour deterministically testable.
 *
 * Implements docs/PROTOCOL.md and docs/SPEC.md (modes, watchdog, sonar
 * interlock, battery thresholds, slew limiting, telemetry).
 */
#ifndef ESPRTOS_H
#define ESPRTOS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define ESPRTOS_LINE_MAX 64 /* max chars per command line, excl. newline */
#define ESPRTOS_JOINTS 5    /* J1..J4 arm joints (tenths of a degree) + gripper (0..1000) */

typedef enum {
    ESPRTOS_BOOT = 0,
    ESPRTOS_BENCH,
    ESPRTOS_TELEOP,
    ESPRTOS_RECORD,
    ESPRTOS_AUTOPILOT,
    ESPRTOS_FAULT
} esprtos_mode_t;

typedef enum {
    ESPRTOS_FAULT_NONE = 0,
    ESPRTOS_FAULT_WATCHDOG = 1,
    ESPRTOS_FAULT_LOWVOLT = 2,
    ESPRTOS_FAULT_BUMPER = 3
} esprtos_fault_t;

/* Called once per complete outgoing line (without trailing newline). */
typedef void (*esprtos_tx_fn)(void *ctx, const char *line);

typedef struct {
    uint32_t heartbeat_timeout_ms;       /* default 500 */
    int32_t  motor_slew_per_sec;         /* max PWM change/sec, default 1500 */
    int32_t  arm_slew_tenths_per_sec;    /* max joint change/sec, default 1200 (120 deg/s) */
    int32_t  joint_min_tenths[ESPRTOS_JOINTS];
    int32_t  joint_max_tenths[ESPRTOS_JOINTS];
    float    volt_warn;                  /* telemetry/state only, default 10.2 */
    float    volt_slow;                  /* speed capped above this cut, default 9.9 */
    float    volt_fault;                 /* FAULT below/at this, default 9.6 */
    int32_t  sonar_stop_cm;              /* forward blocked below this, default 15 */
    int32_t  speed_cap_pct;              /* normal cap, default 100 */
} esprtos_config_t;

/* ------------------------------------------------------------------ */
/* Device profile: everything the flashed firmware knows about THIS    */
/* device (body type, parts present, limits, battery). Persisted by    */
/* the platform layer (NVS on ESP-IDF, file/memory in host sim) and    */
/* adjustable at runtime from the Android app via k<name>=<value>.     */
/* The Android app is the logic owner; the firmware is the device      */
/* expert + safety layer. See docs/ARCHITECTURE.md.                    */
/* ------------------------------------------------------------------ */
#define ESPRTOS_PROFILE_MAGIC 0x45535052u /* 'ESPR' */
#define ESPRTOS_PROFILE_VERSION 1

typedef enum {
    ESPRTOS_BODY_BENCH = 0,
    ESPRTOS_BODY_ROVER_ONLY = 1,
    ESPRTOS_BODY_ROVER_ARM = 2,
    ESPRTOS_BODY_ARM_ONLY = 3
} esprtos_body_t;

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint8_t  body;                 /* esprtos_body_t */
    char     name[24];             /* e.g. "ESPRTOS-ROVER-ARM" */
    char     device_id[16];        /* e.g. "ESPRTOS001" */
    /* runtime configuration (Android-adjustable, persisted) */
    int32_t  hb_timeout_ms;
    int32_t  speed_cap_pct;
    int32_t  motor_slew;           /* PWM/s */
    int32_t  arm_slew;             /* tenths of a degree/s */
    int32_t  sonar_stop_cm;
    int32_t  volt_warn_dv;         /* deci-volts (102 = 10.2 V) */
    int32_t  volt_slow_dv;
    int32_t  volt_fault_dv;
    int32_t  batt_cells;
    int32_t  joint_min_tenths[ESPRTOS_JOINTS];
    int32_t  joint_max_tenths[ESPRTOS_JOINTS];
    uint8_t  motor_invert_l, motor_invert_r;
    /* hardware population (set by body profile; feature toggles for
     * sonar/bumper/leds/indicators may be changed at runtime) */
    uint8_t  has_voltage, has_indicators, has_sonar, has_bumper;
    uint8_t  has_encoders, has_leds;
    uint8_t  has_arm, has_gripper, joint_feedback, arm_joints; /* feedback: 0 estimated, 1 encoder */
} esprtos_profile_t;

/* Platform persistence hooks. load returns true when a valid saved
 * profile was copied to *out. save is called after every accepted
 * runtime configuration change. */
typedef bool (*esprtos_store_load_fn)(void *ctx, esprtos_profile_t *out);
typedef void (*esprtos_store_save_fn)(void *ctx, const esprtos_profile_t *profile);

/* Sensor snapshot supplied by the HAL (or the virtual plant in host_sim). */
typedef struct {
    float    battery_v;
    int32_t  sonar_cm;                   /* >=300 means "no echo" */
    int32_t  wheel_l_rpm;
    int32_t  wheel_r_rpm;
    bool     bumper;                     /* front bumper switch pressed */
    bool     joint_feedback_valid;       /* true only with encoder servos (STS3215) */
    int32_t  joints_fb[ESPRTOS_JOINTS];  /* tenths of a degree; gripper 0..1000 */
} esprtos_inputs_t;

/* Actuator outputs after all safety shaping (interlock, cap, slew). */
typedef struct {
    int32_t motor_l;                     /* -255..255 */
    int32_t motor_r;
    int32_t joints[ESPRTOS_JOINTS];      /* tenths of a degree; gripper 0..1000 */
    int32_t indicator_l;                 /* 0/1 */
    int32_t indicator_r;
    int32_t led_front;                   /* 0..255 */
    int32_t led_back;
    bool    driver_enable;               /* TB6612 STBY */
    esprtos_mode_t mode;
    esprtos_fault_t fault;
} esprtos_outputs_t;

typedef struct {
    esprtos_config_t cfg;
    esprtos_profile_t profile;     /* device identity + runtime config */
    esprtos_store_load_fn store_load;
    esprtos_store_save_fn store_save;
    void               *store_ctx;
    esprtos_mode_t   mode;
    esprtos_fault_t  fault;

    /* heartbeat */
    bool     hb_armed;
    uint32_t last_heartbeat_ms;

    /* commanded targets (post-validation, pre-shaping) */
    int32_t  motor_tgt_l;
    int32_t  motor_tgt_r;
    int32_t  joint_tgt[ESPRTOS_JOINTS];

    /* shaped outputs */
    esprtos_outputs_t out;

    /* telemetry intervals (ms, 0 = off) and next-due times */
    uint32_t iv_sonar_ms, iv_wheel_ms, iv_volt_ms, iv_joint_ms;
    uint32_t due_sonar_ms, due_wheel_ms, due_volt_ms, due_joint_ms;

    /* injected sensor snapshot (for feed-time replies like q/f) */
    esprtos_inputs_t last_inputs;
    bool     inputs_valid;

    uint32_t last_tick_ms;
    bool     tick_started;

    /* line parser */
    char     line[ESPRTOS_LINE_MAX + 1];
    uint8_t  line_len;
    bool     line_overflow;
} esprtos_t;

void esprtos_default_config(esprtos_config_t *cfg);
void esprtos_init(esprtos_t *core, const esprtos_config_t *cfg);

/* Full init with device profile + persistence. If load succeeds and the
 * saved profile is valid it wins; else *profile (or factory defaults for
 * BODY_ROVER_ARM built from cfg) is used. Store callbacks may be NULL. */
void esprtos_init_ex(esprtos_t *core, const esprtos_config_t *cfg,
                     const esprtos_profile_t *profile,
                     esprtos_store_load_fn load_fn,
                     esprtos_store_save_fn save_fn, void *store_ctx);

/* Feed raw bytes from any transport (USB CDC / BLE / UART). Responses are
 * emitted line-by-line through tx. */
void esprtos_feed(esprtos_t *core, const char *data, size_t len,
                  uint32_t now_ms, esprtos_tx_fn tx, void *tx_ctx);

/* Periodic control step (call every 20 ms in firmware; virtual clock in
 * host_sim). Applies watchdog/interlock/slew and due telemetry. */
void esprtos_tick(esprtos_t *core, const esprtos_inputs_t *inputs,
                  uint32_t now_ms, esprtos_tx_fn tx, void *tx_ctx);

const esprtos_outputs_t *esprtos_get_outputs(const esprtos_t *core);
const char *esprtos_mode_name(esprtos_mode_t mode);

#endif /* ESPRTOS_H */
