/*
 * drone_viz.c - live 3D attitude viewer for the ARIES + MPU6050 firmware
 *
 * Reads the calibrated data lines the board prints over UART:
 *     ax ay az | gx gy gz | temp | ok=.. bad=..
 *     (accel in mg, gyro in 0.1 deg/s)
 * runs a complementary filter (roll/pitch from accel+gyro, yaw from gyro)
 * and draws a quadcopter that follows the sensor.
 *
 * Build (Arch):   sudo pacman -S raylib
 *                 gcc drone_viz.c -o drone_viz -lraylib -lm
 * Build (Ubuntu): build raylib from source, then the same gcc line.
 * Run:            ./drone_viz /dev/ttyUSB0
 *                 (close minicom first - only one program can own the port)
 *
 * Keys:
 *   C        level: treat current attitude as zero
 *   R        reset yaw to 0
 *   1 2 3    invert roll / pitch / yaw (if the model moves the wrong way)
 *   [ ]      filter alpha down / up (more accel / more gyro)
 *   mouse    right-drag to orbit, wheel to zoom
 *   ESC      quit
 *
 * Axis mapping (sensor -> screen): X forward (red arms are the front),
 * Y left, Z up. Roll = about X, pitch = about Y, yaw = about Z.
 */

#include "raylib.h"
#include "rlgl.h"

#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#define BAUD        B115200
#define HIST_N      400
#define R2D         (180.0 / M_PI)

/* ------------------------------------------------------------------ */
/* serial                                                              */
/* ------------------------------------------------------------------ */

static int serial_open(const char *dev)
{
    int fd = open(dev, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) return -1;

    struct termios t;
    if (tcgetattr(fd, &t) != 0) { close(fd); return -1; }
    cfmakeraw(&t);
    cfsetispeed(&t, BAUD);
    cfsetospeed(&t, BAUD);
    t.c_cflag |= CLOCAL | CREAD;
    t.c_cflag &= ~(CRTSCTS | HUPCL);
    t.c_cc[VMIN] = 0;
    t.c_cc[VTIME] = 0;
    if (tcsetattr(fd, TCSANOW, &t) != 0) { close(fd); return -1; }
    tcflush(fd, TCIFLUSH);
    return fd;
}

static double now_s(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

/* ------------------------------------------------------------------ */
/* attitude state                                                      */
/* ------------------------------------------------------------------ */

typedef struct {
    /* latest sample */
    int ax, ay, az;          /* mg */
    int gx, gy, gz;          /* 0.1 dps */
    /* filter */
    double roll, pitch, yaw; /* deg */
    double alpha;
    int    have_first;
    double last_t;
    /* user adjustments */
    double level_roll, level_pitch;
    int    sign_roll, sign_pitch, sign_yaw;
    /* stats */
    unsigned long lines;
    double rate_hz, rate_t0;
    unsigned long rate_count;
    double last_rx;
    char   last_msg[128];
} att_t;

static void att_update(att_t *a, int ax, int ay, int az, int gx, int gy, int gz)
{
    double t = now_s();
    a->ax = ax; a->ay = ay; a->az = az;
    a->gx = gx; a->gy = gy; a->gz = gz;

    double fax = ax, fay = ay, faz = az;
    double roll_acc  = atan2(fay, faz) * R2D;
    double pitch_acc = atan2(-fax, sqrt(fay * fay + faz * faz)) * R2D;

    if (!a->have_first) {
        a->roll = roll_acc;
        a->pitch = pitch_acc;
        a->yaw = 0;
        a->have_first = 1;
        a->last_t = t;
        return;
    }

    double dt = t - a->last_t;
    a->last_t = t;
    if (dt <= 0 || dt > 0.25) dt = 0.02;  /* gap (e.g. reconnect): don't jump */

    double rx = gx / 10.0, ry = gy / 10.0, rz = gz / 10.0;   /* deg/s */

    /* reject accel when it is far from 1 g (shaking) */
    double amag = sqrt(fax * fax + fay * fay + faz * faz);   /* mg */
    double alpha = (amag > 700 && amag < 1300) ? a->alpha : 1.0;

    a->roll  = alpha * (a->roll  + rx * dt) + (1.0 - alpha) * roll_acc;
    a->pitch = alpha * (a->pitch + ry * dt) + (1.0 - alpha) * pitch_acc;

    if (fabs(rz) > 0.5)                      /* small deadband against drift */
        a->yaw += rz * dt;
    if (a->yaw > 180) a->yaw -= 360;
    if (a->yaw < -180) a->yaw += 360;
}

static void handle_line(att_t *a, const char *line,
                        float *hist_r, float *hist_p, int *hist_i)
{
    int ax, ay, az, gx, gy, gz;
    if (sscanf(line, " %d %d %d | %d %d %d |", &ax, &ay, &az, &gx, &gy, &gz) == 6) {
        att_update(a, ax, ay, az, gx, gy, gz);
        a->lines++;
        a->rate_count++;
        a->last_rx = now_s();

        double r = (a->roll - a->level_roll) * a->sign_roll;
        double p = (a->pitch - a->level_pitch) * a->sign_pitch;
        hist_r[*hist_i] = (float)r;
        hist_p[*hist_i] = (float)p;
        *hist_i = (*hist_i + 1) % HIST_N;
    } else if (line[0]) {
        /* banner / calibration text: show the most recent one */
        snprintf(a->last_msg, sizeof a->last_msg, "%s", line);
    }
}

/* ------------------------------------------------------------------ */
/* drawing                                                             */
/* ------------------------------------------------------------------ */

static void draw_drone(float spin)
{
    /* body */
    DrawCube((Vector3){ 0, 0, 0 }, 0.55f, 0.14f, 0.55f, (Color){ 60, 60, 70, 255 });
    DrawCubeWires((Vector3){ 0, 0, 0 }, 0.55f, 0.14f, 0.55f, BLACK);

    /* top plate + "camera" on the nose */
    DrawCube((Vector3){ 0, 0.09f, 0 }, 0.4f, 0.04f, 0.4f, (Color){ 90, 90, 100, 255 });
    DrawCube((Vector3){ 0.33f, 0, 0 }, 0.12f, 0.1f, 0.14f, ORANGE);

    /* four arms in X configuration, front = +X (red), back = blue */
    const float arm_angle[4] = { 45, -45, 135, -135 };
    for (int i = 0; i < 4; i++) {
        int front = (i < 2);
        Color arm_c = front ? (Color){ 200, 40, 40, 255 } : (Color){ 40, 80, 200, 255 };

        rlPushMatrix();
        rlRotatef(arm_angle[i], 0, 1, 0);

        DrawCube((Vector3){ 0.55f, 0, 0 }, 0.9f, 0.05f, 0.07f, arm_c);

        /* motor */
        DrawCylinder((Vector3){ 1.0f, -0.05f, 0 }, 0.09f, 0.09f, 0.14f, 16, DARKGRAY);

        /* spinning prop (alternate directions like a real quad) */
        rlPushMatrix();
        rlTranslatef(1.0f, 0.11f, 0);
        rlRotatef(spin * ((i == 0 || i == 3) ? 1.f : -1.f), 0, 1, 0);
        DrawCube((Vector3){ 0, 0, 0 }, 0.75f, 0.01f, 0.06f, (Color){ 220, 220, 220, 200 });
        rlPopMatrix();

        /* prop guard ring */
        DrawCircle3D((Vector3){ 1.0f, 0.11f, 0 }, 0.4f, (Vector3){ 1, 0, 0 }, 90,
                     front ? (Color){ 255, 120, 120, 120 } : (Color){ 120, 150, 255, 120 });

        rlPopMatrix();
    }

    /* body axes: X fwd red, Y left green, Z up blue */
    DrawLine3D((Vector3){ 0, 0, 0 }, (Vector3){ 1.6f, 0, 0 }, RED);
    DrawLine3D((Vector3){ 0, 0, 0 }, (Vector3){ 0, 0, -1.2f }, GREEN);
    DrawLine3D((Vector3){ 0, 0, 0 }, (Vector3){ 0, 1.2f, 0 }, BLUE);
}

static void draw_history(const float *hr, const float *hp, int hi, int x, int y, int w, int h)
{
    DrawRectangle(x, y, w, h, Fade(BLACK, 0.55f));
    DrawRectangleLines(x, y, w, h, GRAY);
    int cy = y + h / 2;
    DrawLine(x, cy, x + w, cy, DARKGRAY);
    DrawText("+90", x + 4, y + 2, 10, GRAY);
    DrawText("-90", x + 4, y + h - 12, 10, GRAY);

    for (int k = 1; k < HIST_N; k++) {
        int i0 = (hi + k - 1) % HIST_N, i1 = (hi + k) % HIST_N;
        float x0 = x + (float)(k - 1) * w / HIST_N, x1 = x + (float)k * w / HIST_N;
        DrawLine((int)x0, cy - (int)(hr[i0] / 90.f * h / 2), (int)x1, cy - (int)(hr[i1] / 90.f * h / 2), RED);
        DrawLine((int)x0, cy - (int)(hp[i0] / 90.f * h / 2), (int)x1, cy - (int)(hp[i1] / 90.f * h / 2), GREEN);
    }
    DrawText("roll", x + w - 70, y + 4, 12, RED);
    DrawText("pitch", x + w - 38, y + 4, 12, GREEN);
}

/* ------------------------------------------------------------------ */
/* main                                                                */
/* ------------------------------------------------------------------ */

int main(int argc, char **argv)
{
    const char *dev = (argc > 1) ? argv[1] : "/dev/ttyUSB0";

    att_t a;
    memset(&a, 0, sizeof a);
    a.alpha = 0.98;
    a.sign_roll = a.sign_pitch = a.sign_yaw = 1;
    snprintf(a.last_msg, sizeof a.last_msg, "waiting for data...");

    static float hist_r[HIST_N], hist_p[HIST_N];
    int hist_i = 0;

    int fd = serial_open(dev);
    double last_try = now_s();
    if (fd < 0) fprintf(stderr, "cannot open %s: %s (will keep retrying)\n", dev, strerror(errno));

    char line[256];
    size_t llen = 0;

    SetConfigFlags(FLAG_MSAA_4X_HINT | FLAG_WINDOW_RESIZABLE);
    InitWindow(1100, 720, "ARIES MPU6050 - drone attitude");
    SetTargetFPS(60);

    Camera3D cam = { 0 };
    float cam_az = 0.8f, cam_el = 0.45f, cam_dist = 5.5f;
    cam.target = (Vector3){ 0, 0.6f, 0 };
    cam.up = (Vector3){ 0, 1, 0 };
    cam.fovy = 45;
    cam.projection = CAMERA_PERSPECTIVE;

    float spin = 0;
    a.rate_t0 = now_s();

    while (!WindowShouldClose()) {
        /* ---- serial: read everything available, split into lines ---- */
        if (fd < 0 && now_s() - last_try > 1.0) {
            fd = serial_open(dev);
            last_try = now_s();
        }
        if (fd >= 0) {
            char buf[512];
            for (;;) {
                ssize_t n = read(fd, buf, sizeof buf);
                if (n > 0) {
                    for (ssize_t i = 0; i < n; i++) {
                        char c = buf[i];
                        if (c == '\r') continue;
                        if (c == '\n' || llen >= sizeof line - 1) {
                            line[llen] = 0;
                            handle_line(&a, line, hist_r, hist_p, &hist_i);
                            llen = 0;
                        } else {
                            line[llen++] = c;
                        }
                    }
                } else if (n == 0 || errno == EAGAIN || errno == EWOULDBLOCK) {
                    break;
                } else {           /* unplugged */
                    close(fd);
                    fd = -1;
                    last_try = now_s();
                    break;
                }
            }
        }

        double t = now_s();
        if (t - a.rate_t0 >= 1.0) {
            a.rate_hz = a.rate_count / (t - a.rate_t0);
            a.rate_count = 0;
            a.rate_t0 = t;
        }

        /* ---- keys ---- */
        if (IsKeyPressed(KEY_C)) { a.level_roll = a.roll; a.level_pitch = a.pitch; }
        if (IsKeyPressed(KEY_R)) a.yaw = 0;
        if (IsKeyPressed(KEY_ONE))   a.sign_roll  = -a.sign_roll;
        if (IsKeyPressed(KEY_TWO))   a.sign_pitch = -a.sign_pitch;
        if (IsKeyPressed(KEY_THREE)) a.sign_yaw   = -a.sign_yaw;
        if (IsKeyPressed(KEY_LEFT_BRACKET))  a.alpha = fmax(0.80, a.alpha - 0.01);
        if (IsKeyPressed(KEY_RIGHT_BRACKET)) a.alpha = fmin(0.999, a.alpha + 0.01);

        /* ---- camera orbit ---- */
        if (IsMouseButtonDown(MOUSE_BUTTON_RIGHT)) {
            Vector2 d = GetMouseDelta();
            cam_az -= d.x * 0.01f;
            cam_el += d.y * 0.01f;
            if (cam_el < 0.05f) cam_el = 0.05f;
            if (cam_el > 1.5f) cam_el = 1.5f;
        }
        cam_dist -= GetMouseWheelMove() * 0.4f;
        if (cam_dist < 2.5f) cam_dist = 2.5f;
        if (cam_dist > 15.f) cam_dist = 15.f;
        cam.position = (Vector3){
            cam.target.x + cam_dist * cosf(cam_el) * cosf(cam_az),
            cam.target.y + cam_dist * sinf(cam_el),
            cam.target.z + cam_dist * cosf(cam_el) * sinf(cam_az)
        };

        double roll  = (a.roll  - a.level_roll)  * a.sign_roll;
        double pitch = (a.pitch - a.level_pitch) * a.sign_pitch;
        double yaw   = a.yaw * a.sign_yaw;

        int live = (t - a.last_rx) < 1.0;
        spin += live ? 25.f : 0.f;

        /* ---- draw ---- */
        BeginDrawing();
        ClearBackground((Color){ 25, 28, 34, 255 });

        BeginMode3D(cam);
        DrawGrid(24, 0.5f);

        rlPushMatrix();
        rlTranslatef(0, 0.6f, 0);
        /* Z-Y-X order: yaw about up, pitch about left (screen -Z), roll about forward */
        rlRotatef((float)yaw,   0, 1, 0);
        rlRotatef((float)pitch, 0, 0, -1);
        rlRotatef((float)roll,  1, 0, 0);
        draw_drone(spin);
        rlPopMatrix();

        /* shadow-ish marker on the ground */
        DrawCylinder((Vector3){ 0, 0.001f, 0 }, 1.3f, 1.3f, 0.001f, 32, Fade(BLACK, 0.25f));
        EndMode3D();

        /* ---- HUD ---- */
        int W = GetScreenWidth(), H = GetScreenHeight();
        DrawRectangle(10, 10, 360, 200, Fade(BLACK, 0.55f));
        DrawText(TextFormat("ROLL   %7.1f deg", roll),  20, 20, 22, RED);
        DrawText(TextFormat("PITCH  %7.1f deg", pitch), 20, 46, 22, GREEN);
        DrawText(TextFormat("YAW    %7.1f deg", yaw),   20, 72, 22, SKYBLUE);
        DrawText(TextFormat("acc mg  %6d %6d %6d", a.ax, a.ay, a.az), 20, 104, 16, LIGHTGRAY);
        DrawText(TextFormat("gyr dps %6.1f %6.1f %6.1f", a.gx / 10.0, a.gy / 10.0, a.gz / 10.0),
                 20, 124, 16, LIGHTGRAY);
        DrawText(TextFormat("alpha %.3f   rate %.1f Hz   samples %lu", a.alpha, a.rate_hz, a.lines),
                 20, 146, 14, GRAY);
        DrawText(TextFormat("%s %s", dev, fd < 0 ? "NOT OPEN (retrying)" : live ? "LIVE" : "no data"),
                 20, 166, 14, fd < 0 ? RED : live ? LIME : ORANGE);
        DrawText(TextFormat("sign r/p/y: %+d %+d %+d", a.sign_roll, a.sign_pitch, a.sign_yaw),
                 20, 186, 14, GRAY);

        DrawText("C level  R yaw0  1/2/3 invert  [ ] alpha  RMB orbit  wheel zoom",
                 W - 560, 14, 14, GRAY);
        DrawText(a.last_msg, W - 560, 34, 12, DARKGRAY);

        draw_history(hist_r, hist_p, hist_i, 10, H - 150, W - 20, 140);

        EndDrawing();
    }

    if (fd >= 0) close(fd);
    CloseWindow();
    return 0;
}
