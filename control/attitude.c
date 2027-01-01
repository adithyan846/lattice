#include "attitude.h"

/* cos(85 deg): limits tan(pitch) to 11.4 near vertical, see euler_rates() */
#define ATT_MIN_COS_PITCH   F16(0.0871557)

/* How fast roll and pitch change, from the three body rates.
 *
 * The gyro measures turns about the drone's own axes.  Roll and pitch are
 * measured from the horizon, so when the drone is tilted its yaw axis is too,
 * and a yaw turn moves the tilt from one angle to the other:
 *     roll'  = gx + tan(pitch) * (gy*sin(roll) + gz*cos(roll))
 *     pitch' = gy*cos(roll) - gz*sin(roll)
 *
 * At 90 deg pitch tan() is infinite: roll and yaw are then the same turn and
 * roll has no meaning.  From 85 to 95 deg tan() is held at its 85 deg value,
 * so roll' stays finite but is too small.  Passing through that zone while
 * yawing can leave a roll error, which the accelerometer then removes. */
static void euler_rates(fix16_t roll, fix16_t pitch,
                        fix16_t gx, fix16_t gy, fix16_t gz,
                        fix16_t *roll_rate, fix16_t *pitch_rate) {
    fix16_t sr = fix16_sin(roll);
    fix16_t cr = fix16_cos(roll);
    fix16_t sp = fix16_sin(pitch);
    fix16_t cp = fix16_cos(pitch);

    if (cp >= 0 && cp < ATT_MIN_COS_PITCH)  cp = ATT_MIN_COS_PITCH;
    if (cp < 0 && cp > -ATT_MIN_COS_PITCH)  cp = -ATT_MIN_COS_PITCH;

    fix16_t turn = fix16_add(fix16_mul(gy, sr), fix16_mul(gz, cr));

    *roll_rate  = fix16_add(gx, fix16_mul(fix16_div(sp, cp), turn));
    *pitch_rate = fix16_sub(fix16_mul(gy, cr), fix16_mul(gz, sr));
}

void attitude_init(attitude_t *a, fix16_t alpha, fix16_t acc_cutoff_hz, fix16_t dt) {
    a->roll  = 0;
    a->pitch = 0;
    a->alpha = alpha;
    a->one_minus_alpha = fix16_sub(F16(1.0), alpha);
    a->acc_min_sq = F16(0.81);     /* 0.9 g, squared */
    a->acc_max_sq = F16(1.21);     /* 1.1 g, squared */
    for (int i = 0; i < 3; i++) pt1_init(&a->acc_lpf[i], acc_cutoff_hz, dt);
    a->acc_lpf_primed = 0;
    a->acc_used = 0;
    a->initialised = 0;
}

void attitude_update(attitude_t *a,
                     fix16_t gx, fix16_t gy, fix16_t gz,
                     fix16_t ax, fix16_t ay, fix16_t az,
                     fix16_t dt) {
    /* start the filters from the first real reading, not from 0 */
    if (!a->acc_lpf_primed) {
        a->acc_lpf[0].state = ax;
        a->acc_lpf[1].state = ay;
        a->acc_lpf[2].state = az;
        a->acc_lpf_primed = 1;
    }

    /* smooth the accelerometer before trusting it */
    ax = pt1_apply(&a->acc_lpf[0], ax);
    ay = pt1_apply(&a->acc_lpf[1], ay);
    az = pt1_apply(&a->acc_lpf[2], az);

    /* gyro prediction: where we were, plus how far we rotated */
    fix16_t roll_rate, pitch_rate;
    euler_rates(a->roll, a->pitch, gx, gy, gz, &roll_rate, &pitch_rate);
    fix16_t roll_pred  = fix16_add(a->roll,  fix16_mul(roll_rate, dt));
    fix16_t pitch_pred = fix16_add(a->pitch, fix16_mul(pitch_rate, dt));

    /* gravity alone is exactly 1 g; far from 1 g means the drone is accelerating */
    fix16_t mag_sq = fix16_add(fix16_add(fix16_mul(ax, ax), fix16_mul(ay, ay)),
                               fix16_mul(az, az));
    a->acc_used = (mag_sq >= a->acc_min_sq) && (mag_sq <= a->acc_max_sq);

    if (!a->acc_used) {
        a->roll  = roll_pred;
        a->pitch = pitch_pred;
        return;
    }

    /* tilt from the direction of gravity.
     * Body frame is FRD (x forward, y right, z down), so the accelerometer
     * reports (0, 0, -1 g) at level and the signs are inverted relative to
     * a z-up sensor. */
    fix16_t roll_acc  = fix16_atan2(fix16_sub(0, ay), fix16_sub(0, az));
    fix16_t yz        = fix16_sqrt(fix16_add(fix16_mul(ay, ay), fix16_mul(az, az)));
    fix16_t pitch_acc = fix16_atan2(ax, yz);

    /* first good reading: start from the accelerometer instead of 0 */
    if (!a->initialised) {
        a->roll  = roll_acc;
        a->pitch = pitch_acc;
        a->initialised = 1;
        return;
    }

    /* angle = pred + (1 - alpha) * (acc - pred) */
    a->roll  = fix16_add(roll_pred,
                 fix16_mul(a->one_minus_alpha, fix16_sub(roll_acc, roll_pred)));
    a->pitch = fix16_add(pitch_pred,
                 fix16_mul(a->one_minus_alpha, fix16_sub(pitch_acc, pitch_pred)));
}
