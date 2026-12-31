/*
 * ESPRTOS host virtual-environment simulator.
 *
 * Runs the identical portable core (components/esprtos_core) on the host
 * against a virtual plant: DC motors with first-order lag, wheel encoders
 * derived from motor speed, an obstacle whose distance shrinks as the
 * robot drives forward, and a scriptable battery. A scripted "phone"
 * sends PROTOCOL.md lines exactly as the OpenBot app would and asserts
 * the safety behaviours (watchdog, sonar interlock, slew, clamping...).
 *
 * Usage:
 *   ./esprtos_sim              run the deterministic self-test (exit !=0 on failure)
 *   ./esprtos_sim --interactive  read command lines from stdin, one per step
 *
 * Virtual clock advances 20 ms per control tick (the firmware's 50 Hz loop).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esprtos.h"

#define HIST_MAX 8192
#define HIST_LEN 80
#define STEP_MS 20

static esprtos_t core;
static uint32_t now_ms = 0;

/* ---- virtual plant ---- */
typedef struct {
    double motor_l;          /* actual PWM-equivalent, first-order lag */
    double motor_r;
    double dist_cm;          /* distance to obstacle ahead */
    double battery_v;
} plant_t;
static plant_t plant;

/* ---- tx capture (ESP -> phone) ---- */
static char hist[HIST_MAX][HIST_LEN];
static int  hist_n = 0;

static void sim_tx(void *ctx, const char *line)
{
    (void)ctx;
    printf("<< %s\n", line);
    if (hist_n < HIST_MAX) {
        strncpy(hist[hist_n], line, HIST_LEN - 1);
        hist[hist_n][HIST_LEN - 1] = '\0';
        hist_n++;
    }
}

static int saw(const char *substr)
{
    int i;
    for (i = 0; i < hist_n; i++) {
        if (strstr(hist[i], substr) != NULL) {
            return 1;
        }
    }
    return 0;
}

static int count_prefix(char c)
{
    int i, n = 0;
    for (i = 0; i < hist_n; i++) {
        if (hist[i][0] == c) {
            n++;
        }
    }
    return n;
}

/* ---- phone side ---- */
static void phone_send(const char *line)
{
    char buf[256];
    printf(">> %s\n", line);
    snprintf(buf, sizeof(buf), "%s\n", line);
    esprtos_feed(&core, buf, strlen(buf), now_ms, sim_tx, NULL);
}

static void build_inputs(esprtos_inputs_t *in)
{
    memset(in, 0, sizeof(*in));
    in->battery_v = (float)plant.battery_v;
    in->sonar_cm = plant.dist_cm > 400.0 ? 999 : (int32_t)plant.dist_cm;
    in->wheel_l_rpm = (int32_t)(plant.motor_l / 255.0 * 320.0);
    in->wheel_r_rpm = (int32_t)(plant.motor_r / 255.0 * 320.0);
    in->bumper = false;
    in->joint_feedback_valid = false; /* v1 MG996R: estimated, per SPEC */
}

static void plant_update(const esprtos_outputs_t *out, uint32_t dt_ms)
{
    const double dt = dt_ms / 1000.0;
    const double alpha = dt / (0.12 + dt); /* motor lag tau = 120 ms */
    double speed_mps;
    plant.motor_l += (out->motor_l - plant.motor_l) * alpha;
    plant.motor_r += (out->motor_r - plant.motor_r) * alpha;
    speed_mps = (plant.motor_l + plant.motor_r) / 2.0 / 255.0 * 0.9;
    plant.dist_cm -= speed_mps * dt * 100.0;
    if (plant.dist_cm < 8.0) {
        plant.dist_cm = 8.0;
    }
    if (plant.dist_cm > 400.0) {
        plant.dist_cm = 400.0;
    }
}

/* Advance the virtual clock n ticks (20 ms each). */
static void step(int n)
{
    int i;
    for (i = 0; i < n; i++) {
        esprtos_inputs_t in;
        build_inputs(&in);
        now_ms += STEP_MS;
        esprtos_tick(&core, &in, now_ms, sim_tx, NULL);
        plant_update(esprtos_get_outputs(&core), STEP_MS);
    }
}

/* Drive with a repeating command (phone heartbeat at 10 Hz) for n ticks. */
static void drive_ticks(const char *cmd, int ticks)
{
    int i;
    for (i = 0; i < ticks; i++) {
        if (i % 5 == 0) {
            phone_send(cmd);
        }
        step(1);
    }
}

/* ---- assertions ---- */
static int checks_total = 0;
static int checks_failed = 0;

#define CHECK(cond, name) do { \
    checks_total++; \
    if (cond) { printf("PASS: %s\n", name); } \
    else { printf("FAIL: %s\n", name); checks_failed++; } \
} while (0)

static int run_selftest(void)
{
    esprtos_config_t cfg;
    const esprtos_outputs_t *out;
    int i;
    int interlock_seen = 0;

    esprtos_default_config(&cfg);
    esprtos_init(&core, &cfg);
    memset(&plant, 0, sizeof(plant));
    plant.dist_cm = 300.0;
    plant.battery_v = 12.4;

    printf("=== ESPRTOS host-sim self-test (virtual 20 ms ticks) ===\n");

    /* 1. Feature query */
    phone_send("f");
    CHECK(saw("fESPRTOS_V1"), "feature reply advertises ESPRTOS_V1");

    /* 2. Heartbeat + telemetry intervals */
    phone_send("h500");
    phone_send("v200");
    phone_send("w200");
    phone_send("s200");
    phone_send("j100");
    step(15); /* 300 ms */
    CHECK(count_prefix('v') >= 1, "battery telemetry v.. flowing");
    CHECK(count_prefix('w') >= 1, "wheel telemetry w.. flowing");
    CHECK(count_prefix('s') >= 1, "sonar telemetry s.. flowing");
    CHECK(count_prefix('j') >= 1 && saw(",e"), "joint telemetry estimated (,e) in v1");

    /* 3. Enter TELEOP */
    phone_send("mteleop");
    out = esprtos_get_outputs(&core);
    CHECK(out->mode == ESPRTOS_TELEOP, "mteleop enters TELEOP");

    /* 4. Drive forward until the sonar interlock zone (<15 cm) */
    for (i = 0; i < 600 && !interlock_seen; i++) {
        if (i % 5 == 0) {
            phone_send("c150,150");
        }
        step(1);
        if (plant.dist_cm < (double)cfg.sonar_stop_cm) {
            /* keep commanding forward a little; outputs must slew to 0 */
            drive_ticks("c150,150", 10);
            out = esprtos_get_outputs(&core);
            if (out->motor_l == 0 && out->motor_r == 0 &&
                core.motor_tgt_l == 150) {
                interlock_seen = 1;
            }
        }
    }
    printf("INFO: obstacle approach ended at %.1f cm after %d ticks\n",
           plant.dist_cm, i);
    CHECK(interlock_seen, "sonar interlock zeroes forward drive <15 cm (target still 150)");

    /* 5. Reverse away, then stop */
    drive_ticks("c-100,-100", 25);
    out = esprtos_get_outputs(&core);
    CHECK(out->motor_l < 0 && out->motor_r < 0, "reverse drive allowed below 15 cm");
    drive_ticks("c0,0", 25);
    out = esprtos_get_outputs(&core);
    CHECK(out->motor_l == 0 && out->motor_r == 0, "c0,0 stops motors (slew-limited)");

    /* 6. Arm: slew to targets, gripper close */
    phone_send("a0,450,-900,300,600");
    drive_ticks("a0,450,-900,300,600", 100); /* 2 s > worst joint travel */
    out = esprtos_get_outputs(&core);
    CHECK(out->joints[1] == 450 && out->joints[2] == -900 && out->joints[4] == 600,
          "arm joints slew to commanded pose");
    phone_send("a0,450,-900,300,1000");
    drive_ticks("a0,450,-900,300,1000", 50);
    out = esprtos_get_outputs(&core);
    CHECK(out->joints[4] == 1000, "gripper closes (1000)");

    /* 7. Out-of-range arm command rejected, pose unchanged */
    hist_n = 0;
    phone_send("a0,99999,0,0,0");
    out = esprtos_get_outputs(&core);
    CHECK(saw("e3") && out->joints[1] == 450,
          "out-of-range joint rejected with e3, pose unchanged");

    /* 8. RECORD mode round-trip */
    phone_send("mrecord");
    CHECK(esprtos_get_outputs(&core)->mode == ESPRTOS_RECORD, "mrecord from TELEOP");
    phone_send("mteleop");
    CHECK(esprtos_get_outputs(&core)->mode == ESPRTOS_TELEOP, "mteleop from RECORD");

    /* 9. Watchdog: silence the phone, must FAULT within 500 ms */
    step(40); /* 800 ms without c/a */
    out = esprtos_get_outputs(&core);
    CHECK(out->mode == ESPRTOS_FAULT && out->fault == ESPRTOS_FAULT_WATCHDOG &&
          out->motor_l == 0 && out->motor_r == 0 && !out->driver_enable,
          "heartbeat loss -> FAULT(watchdog), motors 0, drivers off");

    /* 10. Drive commands ignored in FAULT; explicit mteleop clears */
    hist_n = 0;
    phone_send("c100,100");
    step(5);
    out = esprtos_get_outputs(&core);
    CHECK(saw("e4") && out->mode == ESPRTOS_FAULT && out->motor_l == 0,
          "c.. in FAULT rejected (e4), still stopped");
    phone_send("mteleop");
    CHECK(esprtos_get_outputs(&core)->mode == ESPRTOS_TELEOP &&
          esprtos_get_outputs(&core)->fault == ESPRTOS_FAULT_NONE,
          "mteleop explicitly clears FAULT");

    /* 11. Low-voltage fault and recovery */
    plant.battery_v = 9.5;
    step(2);
    out = esprtos_get_outputs(&core);
    CHECK(out->mode == ESPRTOS_FAULT && out->fault == ESPRTOS_FAULT_LOWVOLT,
          "battery <=9.6 V -> FAULT(lowvolt)");
    plant.battery_v = 12.2;
    phone_send("mteleop");
    CHECK(esprtos_get_outputs(&core)->mode == ESPRTOS_TELEOP,
          "battery restored + mteleop recovers");

    /* 12. Protocol errors */
    hist_n = 0;
    phone_send("x123");
    CHECK(saw("e1"), "unknown command -> e1");
    hist_n = 0;
    {
        char big[90];
        memset(big, 'x', sizeof(big) - 1);
        big[sizeof(big) - 1] = '\0';
        phone_send(big);
    }
    CHECK(saw("e2"), "over-length line -> e2");
    hist_n = 0;
    phone_send("c999,0");
    CHECK(saw("e3"), "c out of range -> e3");

    /* 13. Obstacle cleared: forward drive works again; mstop parks */
    plant.dist_cm = 250.0;
    drive_ticks("c100,100", 30);
    out = esprtos_get_outputs(&core);
    CHECK(out->motor_l > 0, "forward drive resumes when sonar clear");
    phone_send("mstop");
    drive_ticks("c0,0", 25);
    out = esprtos_get_outputs(&core);
    CHECK(out->motor_l == 0 && out->motor_r == 0, "mstop + c0,0 parks robot");

    printf("=== RESULT: %d/%d checks passed ===\n",
           checks_total - checks_failed, checks_total);
    return checks_failed == 0 ? 0 : 1;
}

static int run_interactive(void)
{
    esprtos_config_t cfg;
    char line[256];
    esprtos_default_config(&cfg);
    esprtos_init(&core, &cfg);
    memset(&plant, 0, sizeof(plant));
    plant.dist_cm = 300.0;
    plant.battery_v = 12.4;
    printf("ESPRTOS interactive sim: type PROTOCOL.md lines, Ctrl-C/D to exit.\n");
    while (fgets(line, sizeof(line), stdin) != NULL) {
        line[strcspn(line, "\r\n")] = '\0';
        if (line[0] == '\0') {
            continue;
        }
        phone_send(line);
        step(1);
        {
            const esprtos_outputs_t *o = esprtos_get_outputs(&core);
            printf("[OUT mode=%s fault=%d ml=%ld mr=%ld j=%ld,%ld,%ld,%ld,%ld]\n",
                   esprtos_mode_name(o->mode), (int)o->fault,
                   (long)o->motor_l, (long)o->motor_r,
                   (long)o->joints[0], (long)o->joints[1], (long)o->joints[2],
                   (long)o->joints[3], (long)o->joints[4]);
        }
    }
    return 0;
}

int main(int argc, char **argv)
{
    if (argc > 1 && strcmp(argv[1], "--interactive") == 0) {
        return run_interactive();
    }
    return run_selftest();
}
