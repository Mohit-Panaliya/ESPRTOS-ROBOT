/*
 * ESPRTOS whole-mission simulation (Linux/WSL2, POSIX sockets + fork).
 *
 * Three components, as in the real system:
 *   PHONE process   - scripted app: vision stub (initial cube pose), wheel
 *                     odometry from telemetry, drive control law, planar
 *                     2-link arm IK, hero-task state machine. Talks ONLY
 *                     via the byte stream, exactly like the Android app.
 *   TRANSPORT       - Unix socketpair byte stream (stands in for USB-CDC;
 *                     same line protocol as BLE). Chunked, unframed bytes.
 *   FIRMWARE process- the real esprtos_core + virtual plant: differential
 *                     rover kinematics (x,y,theta), motor lag, sonar from
 *                     geometry, arm forward kinematics, cube grasp/drop
 *                     physics, box containment check.
 *
 * Hero task: drive to the cube, stop, pick it with the arm (base yaw +
 * shoulder + elbow + wrist + gripper), yaw the arm over the box beside
 * the robot, release. Firmware child exits 0 and sends ##SUCCESS only
 * when the cube is physically inside the box for 1 s (simulated).
 *
 * Simplifications (documented, not hidden): the phone's "camera" is a
 * stub returning the cube's initial relative pose (a perfect detector);
 * the gripper is rigid along the forearm in FK; no wheel slip.
 *
 * Build: make mission   Run: ./mission_sim   (exit code = verdict)
 */
#define _POSIX_C_SOURCE 200809L
#define _DEFAULT_SOURCE 1
#include <errno.h>
#include <math.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>
#include "esprtos.h"

/* ---- shared scenario constants ---- */
#define CUBE_X 1.05
#define CUBE_Y 0.08
#define STOP_X (CUBE_X - 0.27)   /* robot stops 0.27 m before cube centre */
#define STOP_Y CUBE_Y
#define BOX_X  STOP_X
#define BOX_Y  (STOP_Y - 0.26)   /* box beside the robot (right side) */
#define TRACK_M 0.22             /* wheel track width */
#define VMAX_MPS 0.9
#define RPM_AT_VMAX 320.0
#define ARM_BASE_X 0.08          /* arm shoulder offset forward of centre */
#define ARM_BASE_Z 0.18          /* shoulder height above ground */
#define L1_M 0.13
#define L2_M 0.18                /* forearm 0.13 + gripper extension 0.05 */
#define TICK_MS 20
#define TIMEOUT_TICKS 9000       /* 180 s simulated */

static double wrap_angle(double a)
{
    while (a > M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
}

static double clampd(double v, double lo, double hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

/* ================= FIRMWARE + PLANT (child) ================= */

typedef struct {
    double x, y, th;                 /* rover pose */
    double motor_l, motor_r;         /* actual (lagged) PWM */
    double cube_x, cube_y, cube_z;
    bool grasped;
    bool in_box;
    int in_box_ticks;
    bool grasp_announced, drop_announced;
} plant_t;

static int fw_fd;

/* ESP -> phone: one protocol line per write, newline terminated. */
static void fw_tx(void *ctx, const char *line)
{
    (void)ctx;
    char buf[96];
    int n = snprintf(buf, sizeof(buf), "%s\n", line);
    (void)!write(fw_fd, buf, (size_t)n);
}

static void arm_fk(const esprtos_outputs_t *out, double px, double py, double th,
                   double *tip_x, double *tip_y, double *tip_z)
{
    double yaw = out->joints[0] / 572.958;      /* tenths of deg -> rad */
    double sh = out->joints[1] / 572.958;
    double el = out->joints[2] / 572.958;
    /* planar reach from the shoulder axis; shoulder sits ARM_BASE_X ahead
     * of robot centre, yaw rotates the arm plane about the shoulder */
    double planar = L1_M * cos(sh) + L2_M * cos(sh + el);
    double lx = ARM_BASE_X + planar * cos(yaw);
    double ly = planar * sin(yaw);
    double lz = ARM_BASE_Z + L1_M * sin(sh) + L2_M * sin(sh + el);
    *tip_x = px + lx * cos(th) - ly * sin(th);
    *tip_y = py + lx * sin(th) + ly * cos(th);
    *tip_z = lz;
}

/* in-memory profile store (stands in for ESP-IDF NVS); the phone process
 * pushes runtime config at handshake, proving the Android-logic split. */
typedef struct { esprtos_profile_t prof; bool valid; } fw_store_t;
static bool fw_load(void *ctx, esprtos_profile_t *out)
{
    fw_store_t *s = (fw_store_t *)ctx;
    if (!s->valid) return false;
    *out = s->prof;
    return true;
}
static void fw_save(void *ctx, const esprtos_profile_t *p)
{
    fw_store_t *s = (fw_store_t *)ctx;
    s->prof = *p; s->valid = true;
}

static int firmware_main(int fd)
{
    esprtos_t core;
    esprtos_config_t cfg;
    plant_t p;
    uint32_t now_ms = 0;
    int tick = 0;

    fw_fd = fd;
    signal(SIGPIPE, SIG_IGN);
    {
        static fw_store_t fwstore;
        esprtos_default_config(&cfg);
        esprtos_init_ex(&core, &cfg, NULL, fw_load, fw_save, &fwstore);
    }
    memset(&p, 0, sizeof(p));
    p.cube_x = CUBE_X; p.cube_y = CUBE_Y; p.cube_z = 0.025;

    printf("[FW] firmware+plant up (hero task: pick cube -> box)\n");
    fflush(stdout);

    while (tick < TIMEOUT_TICKS) {
        fd_set rf;
        struct timeval tv;
        esprtos_inputs_t in;
        const esprtos_outputs_t *out;
        double vl, vr, v, om, th_mid, tip_x, tip_y, tip_z;
        double fwd, lat;
        char rx[256];
        ssize_t n;
        int i;

        FD_ZERO(&rf);
        FD_SET(fd, &rf);
        tv.tv_sec = 0; tv.tv_usec = 5000; /* 5 ms real per 20 ms sim tick */
        if (select(fd + 1, &rf, NULL, NULL, &tv) > 0 && FD_ISSET(fd, &rf)) {
            n = recv(fd, rx, sizeof(rx), 0);
            if (n == 0) {
                printf("[FW] phone closed stream at t=%.1fs\n", tick * 0.02);
                return 2;
            }
            if (n > 0) {
                esprtos_feed(&core, rx, (size_t)n, now_ms, fw_tx, NULL);
            }
        }

        /* --- build sensor inputs from plant geometry --- */
        memset(&in, 0, sizeof(in));
        in.battery_v = 12.4f - (float)(tick * TICK_MS) * 0.00002f;
        /* sonar: forward projection of cube, only inside a front cone */
        {
            double dx = p.cube_x - p.x, dy = p.cube_y - p.y;
            fwd = dx * cos(p.th) + dy * sin(p.th);
            lat = -dx * sin(p.th) + dy * cos(p.th);
            in.sonar_cm = (fwd > 0.0 && fabs(lat) < 0.12 && !p.grasped &&
                           !p.in_box)
                ? (int32_t)(fwd * 100.0) : 999;
        }
        in.wheel_l_rpm = (int32_t)(p.motor_l / 255.0 * RPM_AT_VMAX);
        in.wheel_r_rpm = (int32_t)(p.motor_r / 255.0 * RPM_AT_VMAX);
        in.bumper = false;
        in.joint_feedback_valid = false;

        now_ms += TICK_MS;
        esprtos_tick(&core, &in, now_ms, fw_tx, NULL);
        out = esprtos_get_outputs(&core);
        tick++;

        /* --- plant: motor lag + differential kinematics --- */
        {
            const double dt = TICK_MS / 1000.0;
            const double alpha = dt / (0.12 + dt);
            p.motor_l += (out->motor_l - p.motor_l) * alpha;
            p.motor_r += (out->motor_r - p.motor_r) * alpha;
            vl = p.motor_l / 255.0 * VMAX_MPS;
            vr = p.motor_r / 255.0 * VMAX_MPS;
            v = (vl + vr) / 2.0;
            om = (vr - vl) / TRACK_M;
            th_mid = p.th + om * dt / 2.0;
            p.x += cos(th_mid) * v * dt;
            p.y += sin(th_mid) * v * dt;
            p.th = wrap_angle(p.th + om * dt);
        }

        /* --- plant: arm FK + grasp / drop physics --- */
        arm_fk(out, p.x, p.y, p.th, &tip_x, &tip_y, &tip_z);
        if (out->joints[4] >= 800 && !p.grasp_announced && !p.grasped) {
            printf("[PLANT] grip closing: tip=(%.3f,%.3f,%.3f) cube=(%.3f,%.3f,%.3f) "
                   "hdist=%.3f robot=(%.3f,%.3f,%.1fdeg)\n",
                   tip_x, tip_y, tip_z, p.cube_x, p.cube_y, p.cube_z,
                   hypot(tip_x - p.cube_x, tip_y - p.cube_y),
                   p.x, p.y, p.th * 57.296);
            fflush(stdout);
            p.grasp_announced = true;
        }
        if (out->joints[4] < 200) {
            p.grasp_announced = false;
        }
        if (!p.grasped && !p.in_box && out->joints[4] >= 800) {
            double d = hypot(tip_x - p.cube_x, tip_y - p.cube_y);
            if (d < 0.04 && tip_z > 0.005 && tip_z < 0.08) {
                p.grasped = true;
                printf("[PLANT] GRASPED cube at t=%.1fs tip=(%.3f,%.3f,%.3f)\n",
                       tick * 0.02, tip_x, tip_y, tip_z);
                fflush(stdout);
            }
        }
        if (p.grasped) {
            p.cube_x = tip_x; p.cube_y = tip_y; p.cube_z = tip_z - 0.025;
            if (out->joints[4] < 200) {
                p.grasped = false;
                if (fabs(tip_x - BOX_X) < 0.09 && fabs(tip_y - BOX_Y) < 0.09) {
                    p.in_box = true;
                    p.cube_x = BOX_X; p.cube_y = BOX_Y; p.cube_z = 0.05;
                    printf("[PLANT] cube released INTO BOX at t=%.1fs\n", tick * 0.02);
                } else {
                    p.cube_z = 0.025;
                    printf("[PLANT] cube DROPPED outside box at (%.3f,%.3f) t=%.1fs\n",
                           tip_x, tip_y, tick * 0.02);
                }
                fflush(stdout);
            }
        }
        if (p.in_box) {
            p.in_box_ticks++;
            if (p.in_box_ticks > 50) {
                printf("[FW] MISSION SUCCESS cube in box, sim t=%.1fs\n", tick * 0.02);
                fflush(stdout);
                (void)!write(fd, "##SUCCESS\n", 10);
                return 0;
            }
        }
        (void)i;
    }
    printf("[FW] MISSION FAIL timeout (grasped=%d in_box=%d cube=(%.3f,%.3f))\n",
           (int)p.grasped, (int)p.in_box, p.cube_x, p.cube_y);
    return 1;
}

/* ================= PHONE (parent) ================= */

typedef enum {
    PH_HANDSHAKE, PH_DRIVE, PH_ALIGN, PH_HOVER, PH_APPROACH, PH_CLOSE,
    PH_LIFT, PH_CARRY, PH_DROP, PH_WAIT
} phase_t;

static int ph_fd;
static char ph_last_sent[128] = "";

static void phone_send(const char *line)
{
    char buf[160];
    int n = snprintf(buf, sizeof(buf), "%s\n", line);
    if (strcmp(line, ph_last_sent) != 0) {
        printf("[PHONE] >> %s\n", line);
        fflush(stdout);
        strncpy(ph_last_sent, line, sizeof(ph_last_sent) - 1);
    }
    (void)!write(ph_fd, buf, (size_t)n);
}

/* Planar 2-link IK. Desired tip in robot frame (tx fwd, ty left, tz up). */
static void arm_ik(double tx, double ty, double tz, int grip, int32_t out[5])
{
    double rx = tx - ARM_BASE_X, ry = ty;
    double yaw = atan2(ry, rx);
    double X = hypot(rx, ry), Z = tz - ARM_BASE_Z;
    double D = (X * X + Z * Z - L1_M * L1_M - L2_M * L2_M) / (2.0 * L1_M * L2_M);
    double elbow, shoulder;
    D = clampd(D, -1.0, 1.0);
    elbow = -acos(D);
    shoulder = atan2(Z, X) - atan2(L2_M * sin(elbow), L1_M + L2_M * cos(elbow));
    out[0] = (int32_t)lrint(yaw * 572.958);
    out[1] = (int32_t)lrint(shoulder * 572.958);
    out[2] = (int32_t)lrint(elbow * 572.958);
    out[3] = (int32_t)lrint(-(shoulder + elbow) * 572.958);
    if (out[3] > 900) out[3] = 900;
    if (out[3] < -900) out[3] = -900;
    out[4] = grip;
}

static int joints_close(const int32_t est[5], const int32_t tgt[5], int tol)
{
    int i;
    for (i = 0; i < 4; i++) {
        if (abs(est[i] - tgt[i]) > tol) {
            return 0;
        }
    }
    return 1;
}

static int phone_main(int fd, pid_t child)
{
    phase_t phase = PH_HANDSHAKE;
    double ex = 0.0, ey = 0.0, eth = 0.0;      /* odometry estimate */
    int32_t jest[5] = {0, 0, 0, 0, 0};
    int32_t jtgt[5] = {0, -450, 900, 0, 0};    /* folded arm pose */
    int motor_l = 0, motor_r = 0;
    int grip = 0;
    int iter = 0, phase_iter = 0, sent_done = 0;
    char rxbuf[2048];
    size_t rxlen = 0;

    ph_fd = fd;
    signal(SIGPIPE, SIG_IGN);
    printf("[PHONE] app start (vision stub: cube at rel. pose known)\n");
    fflush(stdout);

    while (iter < 30000) {
        fd_set rf;
        struct timeval tv;
        char chunk[512];
        ssize_t n;
        int i;

        iter++;
        phase_iter++;

        FD_ZERO(&rf);
        FD_SET(fd, &rf);
        tv.tv_sec = 0; tv.tv_usec = 25000;
        if (select(fd + 1, &rf, NULL, NULL, &tv) > 0 && FD_ISSET(fd, &rf)) {
            n = recv(fd, chunk, sizeof(chunk), 0);
            if (n <= 0) {
                break;
            }
            if (rxlen + (size_t)n >= sizeof(rxbuf)) {
                rxlen = 0; /* resync on overflow (should not happen) */
            }
            memcpy(rxbuf + rxlen, chunk, (size_t)n);
            rxlen += (size_t)n;
            rxbuf[rxlen] = '\0';
            /* process complete lines; keep any partial fragment */
            {
                char *nl;
                while ((nl = memchr(rxbuf, '\n', rxlen)) != NULL) {
                    char line[96];
                    size_t llen = (size_t)(nl - rxbuf);
                    if (llen >= sizeof(line)) {
                        llen = sizeof(line) - 1;
                    }
                    memcpy(line, rxbuf, llen);
                    line[llen] = '\0';
                    rxlen -= (size_t)(nl - rxbuf) + 1;
                    memmove(rxbuf, nl + 1, rxlen);
                    rxbuf[rxlen] = '\0';
                    if (strncmp(line, "##SUCCESS", 9) == 0) {
                        int status = 0;
                        waitpid(child, &status, 0);
                        printf("[PHONE] ##SUCCESS received, firmware exit=%d\n",
                               WIFEXITED(status) ? WEXITSTATUS(status) : -1);
                        return (WIFEXITED(status) && WEXITSTATUS(status) == 0) ? 0 : 1;
                    } else if (line[0] == 'd') {
                        printf("[PHONE] << %s\n", line); fflush(stdout);
                    } else if (line[0] == 'w') {
                        long rl, rr;
                        if (sscanf(line, "w%ld,%ld", &rl, &rr) == 2 &&
                            phase >= PH_DRIVE) {
                            double vl = rl / RPM_AT_VMAX * VMAX_MPS;
                            double vr = rr / RPM_AT_VMAX * VMAX_MPS;
                            double v = (vl + vr) / 2.0;
                            double om = (vr - vl) / TRACK_M;
                            double dt = 0.1; /* w interval set at handshake */
                            double mid = eth + om * dt / 2.0;
                            ex += cos(mid) * v * dt;
                            ey += sin(mid) * v * dt;
                            eth = wrap_angle(eth + om * dt);
                        }
                    } else if (line[0] == 'j') {
                        long j0, j1, j2, j3, j4;
                        char src = '?';
                        if (sscanf(line, "j%ld,%ld,%ld,%ld,%ld,%c",
                                   &j0, &j1, &j2, &j3, &j4, &src) == 6) {
                            jest[0] = (int32_t)j0; jest[1] = (int32_t)j1;
                            jest[2] = (int32_t)j2; jest[3] = (int32_t)j3;
                            jest[4] = (int32_t)j4;
                        }
                    }
                }
            }
        }

        /* ---- state machine (command sent every 4th iter ≈ 100 ms) ---- */
        switch (phase) {
        case PH_HANDSHAKE:
            if (phase_iter == 1) phone_send("f");
            if (phase_iter == 3) phone_send("h500");
            if (phase_iter == 5) {
                phone_send("v200"); phone_send("w100");
                phone_send("s200"); phone_send("j100");
            }
            if (phase_iter == 6) {
                /* Android-logic handshake: read the device profile the
                 * firmware self-describes, then push runtime config. */
                phone_send("d");
                phone_send("kvoltfault=96");
                phone_send("kvoltwarn=102");
                phone_send("kvoltslow=99");
                phone_send("kspeedcap=100");
                phone_send("ksonarstop=15");
                printf("[PHONE] descriptor read; 3S runtime config pushed (no reflash)\n");
                fflush(stdout);
            }
            if (phase_iter == 7) {
                phone_send("mteleop");
                phone_send("a0,-450,900,0,0");
                phase = PH_DRIVE; phase_iter = 0;
                printf("[PHONE] TELEOP: driving to cube (odometry)\n");
                fflush(stdout);
            }
            break;
        case PH_DRIVE: {
            double dx = STOP_X - ex, dy = STOP_Y - ey;
            double dist = hypot(dx, dy);
            double herr = wrap_angle(atan2(dy, dx) - eth);
            double base = clampd(dist * 450.0, 0.0, 130.0);
            double turn = clampd(herr * 120.0, -70.0, 70.0);
            if (dist < 0.03) {
                motor_l = motor_r = 0;
                phase = PH_ALIGN; phase_iter = 0;
                printf("[PHONE] arrived est=(%.3f,%.3f,%.1fdeg) -> ALIGN heading 0\n",
                       ex, ey, eth * 57.296);
                fflush(stdout);
            } else {
                motor_l = (int)clampd(base - turn, -200.0, 200.0);
                motor_r = (int)clampd(base + turn, -200.0, 200.0);
            }
            break;
        }
        case PH_ALIGN: {
            /* Rotate in place to heading 0 (east, cube dead ahead) using
             * odometry, so the arm workspace faces the cube. */
            double herr0 = wrap_angle(0.0 - eth);
            if (fabs(herr0) < 0.05) {
                motor_l = motor_r = 0;
                phone_send("c0,0"); /* park core motor targets before arm phases */
                arm_ik(0.27, 0.0, 0.17, 0, jtgt); /* hover above cube */
                phase = PH_HOVER; phase_iter = 0;
                printf("[PHONE] aligned (err %.1fdeg) -> HOVER\n", herr0 * 57.296);
                fflush(stdout);
            } else {
                double t = clampd(herr0 * 160.0, -90.0, 90.0);
                motor_l = (int)clampd(-t, -120.0, 120.0);
                motor_r = (int)clampd(t, -120.0, 120.0);
            }
            break;
        }
        case PH_HOVER:
            if (phase_iter > 10 && joints_close(jest, jtgt, 40)) {
                arm_ik(0.27, 0.0, 0.035, grip, jtgt); /* descend to cube */
                phase = PH_APPROACH; phase_iter = 0;
                printf("[PHONE] hover reached -> APPROACH\n"); fflush(stdout);
            }
            break;
        case PH_APPROACH:
            if (phase_iter > 10 && joints_close(jest, jtgt, 40)) {
                grip = 1000;
                jtgt[4] = grip;
                phase = PH_CLOSE; phase_iter = 0;
                printf("[PHONE] at cube -> CLOSE gripper\n"); fflush(stdout);
            }
            break;
        case PH_CLOSE:
            if (phase_iter > 60) { /* 1.5 s real ≈ ample sim time to grasp */
                arm_ik(0.27, 0.0, 0.17, grip, jtgt); /* lift, grip held */
                phase = PH_LIFT; phase_iter = 0;
                printf("[PHONE] grip closed -> LIFT\n"); fflush(stdout);
            }
            break;
        case PH_LIFT:
            if (phase_iter > 10 && joints_close(jest, jtgt, 40)) {
                double brx = BOX_X - ex, bry = BOX_Y - ey;
                double c = cos(-eth), s = sin(-eth);
                double bx = brx * c - bry * s;
                double by = brx * s + bry * c;
                arm_ik(bx, by, 0.17, grip, jtgt); /* carry over box */
                phase = PH_CARRY; phase_iter = 0;
                printf("[PHONE] lifted est=(%.3f,%.3f,%.1fdeg) -> CARRY box rel=(%.3f,%.3f)\n",
                       ex, ey, eth * 57.296, bx, by);
                fflush(stdout);
            }
            break;
        case PH_CARRY:
            if (phase_iter > 10 && joints_close(jest, jtgt, 40)) {
                grip = 0;
                jtgt[4] = grip;
                phase = PH_DROP; phase_iter = 0;
                printf("[PHONE] over box -> DROP (open gripper)\n"); fflush(stdout);
            }
            break;
        case PH_DROP:
            if (phase_iter > 40) {
                phase = PH_WAIT; phase_iter = 0;
                printf("[PHONE] dropped, waiting for SUCCESS verdict\n");
                fflush(stdout);
            }
            break;
        case PH_WAIT:
            break;
        }

        if (!sent_done && iter % 4 == 0) {
            char cmd[128];
            if (phase == PH_DRIVE || phase == PH_ALIGN || phase == PH_HANDSHAKE) {
                snprintf(cmd, sizeof(cmd), "c%d,%d", motor_l, motor_r);
            } else {
                snprintf(cmd, sizeof(cmd), "a%ld,%ld,%ld,%ld,%ld",
                         (long)jtgt[0], (long)jtgt[1], (long)jtgt[2],
                         (long)jtgt[3], (long)jtgt[4]);
            }
            phone_send(cmd);
            (void)i;
        }
        if (phase == PH_WAIT && phase_iter > 800) {
            break; /* firmware child will have exited or timed out */
        }
    }

    /* timeout path: ask child to terminate, report its verdict */
    close(fd);
    {
        int status = 0;
        pid_t w = waitpid(child, &status, WNOHANG);
        if (w == 0) {
            kill(child, SIGTERM);
            waitpid(child, &status, 0);
        }
        printf("[PHONE] TIMEOUT/no SUCCESS (fw exit=%d)\n",
               WIFEXITED(status) ? WEXITSTATUS(status) : -1);
    }
    return 1;
}

int main(void)
{
    int sv[2];
    pid_t pid;
    setvbuf(stdout, NULL, _IOLBF, 0);
    if (socketpair(AF_UNIX, SOCK_STREAM, 0, sv) != 0) {
        perror("socketpair");
        return 2;
    }
    printf("=== ESPRTOS whole-mission sim: PHONE <-> socket <-> FIRMWARE+PLANT ===\n");
    pid = fork();
    if (pid < 0) {
        perror("fork");
        return 2;
    }
    if (pid == 0) {
        close(sv[0]);
        _exit(firmware_main(sv[1]));
    }
    close(sv[1]);
    return phone_main(sv[0], pid);
}
