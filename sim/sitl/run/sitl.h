/* sitl.h - what sitl_main.c shares with the radio-link scenarios (sitl_rc.c). */
#ifndef SITL_H
#define SITL_H

#include <stdint.h>
#include <stdbool.h>

/* sitl_hal.c */
void sitl_set_time_us(uint32_t t);
void sitl_get_motors(uint16_t m[4]);
void sitl_uart1_push(const uint8_t *d, uint32_t n);

/* sitl_main.c */
extern bool baro_freeze;    /* no new samples: goes stale        */
extern bool baro_stuck;     /* new samples, always the same value */
extern bool baro_dead;      /* does not answer: read errors, start-up fails */

/* Another drone: set before sim_start().  0 = the standard one (0.327). */
extern double sim_hover;    /* throttle at which it hovers                      */
extern double sim_acc_gain; /* accelerometer scale error, 1 = perfect           */
extern double sim_acc_shift; /* g, added upwards only while the motors turn (vibration) */
extern double sim_vib;      /* g: propeller vibration at hover throttle, grows with thrust */
extern double sim_gyro_vib; /* deg/s: the same for the gyro                     */
extern double sim_acc_dc;   /* g: average error at hover, grows with throttle   */
extern double sim_beat;     /* g: slow swing (aliased vibration), grows with throttle */
extern double sim_beat_hz;
extern double sim_learn;    /* the learned hover is this many times the true one */
extern bool   sim_curve;    /* thrust grows with throttle squared, not linearly */

extern double sim_yaw_deg;  /* where the nose points at the start               */

double   sim_hover_throttle(void);
void     sim_start(double alt_m);
double   sim_time_s(void);
void     sim_ms(void);      /* 1 ms of physics; the flight code every 2nd call */

void csv_header(void);
void csv_row(double t, double roll_sp);

void check(bool ok, const char *what, double got, const char *limit);
int  check_result(void);    /* 0 = every check passed */

/* sitl_rc.c: runs the scenario if the name is one of its own. */
bool sitl_rc_run(const char *name, int *exit_code);
/* sitl_nav.c: the same for names that start with "nav:". */
bool sitl_nav_run(const char *name, int *exit_code);

#endif
