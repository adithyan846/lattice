/***********************************************************************************
 * FILE ID         : preflight.h
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Start-up self test (pre-flight check)
 *
 * Runs once at power-on, BEFORE orchestrator_init(), and checks every part the
 * drone needs to fly, using the existing drivers:
 *
 *   1. ESC outputs   - all four motors held at 1000 us (stopped) first of all
 *   2. IMU           - found, sending data, reads ~1 g, board still and level
 *   3. Barometer     - found, sensible pressure / temperature, not noisy
 *  3b. GPS           - SAM-M10Q answers and sends solutions (fix not required)
 *  3c. Compass       - magnetometer on the GPS module (not required)
 *  3d. ESP32 link    - the ESP32 answers on its port (not required)
 *   4. Receiver      - iBUS link up, throttle low, arm switch off
 *  4b. Live sticks   - move each real stick to both ends; values, bars and
 *                      switch changes are shown live on the console
 *   5. Motor test    - optional, props off, started from the transmitter (AUX2)
 *
 * It prints a PASS / WARN / FAIL line for each, then a summary.  A FAIL on a
 * part the drone cannot fly without (ESC, IMU, receiver) means "not safe to
 * fly": main.c then keeps the motors stopped and does not start flight control.
 ***********************************************************************************/
#ifndef LATTICE_PREFLIGHT_H
#define LATTICE_PREFLIGHT_H

#include <stdint.h>
#include <stdbool.h>

typedef enum
{
    PREFLIGHT_SKIP = 0,     /* not run (e.g. motor test not requested) */
    PREFLIGHT_PASS,
    PREFLIGHT_WARN,         /* works, but something looks off          */
    PREFLIGHT_FAIL,
} preflight_status_t;

typedef struct
{
    preflight_status_t esc;
    preflight_status_t imu;
    preflight_status_t baro;
    preflight_status_t gps;     /* never blocks flight (no GPS modes yet) */
    preflight_status_t compass; /* GPS-module magnetometer                */
    preflight_status_t esp;     /* logger / Wi-Fi link, never blocks flight */
    preflight_status_t rc;
    preflight_status_t sticks;  /* live test: every stick to both ends  */
    preflight_status_t motors;
    bool ok_to_fly;         /* no FAIL on ESC, IMU or receiver */
} preflight_result_t;

/* Run every check once. Blocks for roughly 5-25 s depending on the
 * receiver and whether the motor test is run. */
void preflight_run(preflight_result_t *result);

/* Print the summary table again (main.c repeats it while blocked). */
void preflight_print_summary(const preflight_result_t *result);

#endif
