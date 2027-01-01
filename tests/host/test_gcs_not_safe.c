/***********************************************************************************
 * FILE ID         : test_gcs_not_safe.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : gcs_link.c after a failed self-test (NOT_SAFE, standalone):
 *                   every line type must still reach the PC at its own rate.
 *
 * A barometer reading sleeps for 50 ms (BMP280_MEASURE_DELAY_MS) and only a few
 * bytes leave per loop pass.  Reading it too often once starved the link: the
 * send buffer stayed full and $SYS, $GPS, $RC and $MAG were dropped.
 ***********************************************************************************/
#include "test.h"
#include "fake_hal.h"
#include "fake_orchestrator.h"
#include "hal_timer.h"
#include "gcs_link.h"
#include "tune_link.h"
#include "orchestrator.h"
#include "imu.h"
#include "barometer.h"
#include "compass.h"
#include "gps.h"

#define BARO_BLOCK_MS   50U
#define PASS_US         300U        /* the rest of one loop pass */
#define RUN_MS          10000U

/* ---- sensors that always work -------------------------------------------- */
int imu_update(void) { return 0; }
const char *imu_device_name(void) { return "LSM6DSO"; }
bool imu_get_latest(imu_data_t *d)
{
    memset(d, 0, sizeof(*d));
    d->accel_mg[2] = -1000;
    d->valid = true;
    return true;
}

int barometer_update(void) { fake_time_advance_ms(BARO_BLOCK_MS); return 0; }
bool barometer_get_latest(barometer_data_t *d)
{
    memset(d, 0, sizeof(*d));
    d->pressure_pa = 100292;
    d->valid = true;
    return true;
}

int compass_update(void) { return 0; }
compass_device_t compass_device_selected(void) { return COMPASS_DEVICE_IST8310; }
bool compass_get_latest(compass_data_t *d)
{
    memset(d, 0, sizeof(*d));
    d->valid = true;
    return true;
}

int gps_update(void) { return 0; }
bool gps_alive(uint32_t now_ms) { (void)now_ms; return true; }
bool gps_get_latest(gps_data_t *d)
{
    memset(d, 0, sizeof(*d));
    d->fix = GPS_FIX_3D;
    d->fix_ok = true;
    d->num_sv = 10;
    d->lat_e7 = 123456789;
    d->lon_e7 = 987654321;
    d->valid = true;
    return true;
}

/* ---- the rest of the firmware -------------------------------------------- */
bool tune_link_usb_active(void) { return false; }
bool tune_link_feed_usb(uint8_t b) { (void)b; return false; }
const char *orchestrator_state_name(void) { return "DISARMED"; }

/* ---- test ---------------------------------------------------------------- */
static char text[FAKE_UART_BUF + 1U];

static uint32_t count(const char *what)
{
    uint32_t n = 0;
    for (const char *p = text; (p = strstr(p, what)) != NULL; p++)
        n++;
    return n;
}

static void test_every_line_arrives(void)
{
    gcs_link_init();
    gcs_link_set_standalone(true);

    uint32_t start = (uint32_t)hal_time_ms();
    while ((uint32_t)hal_time_ms() - start < RUN_MS)
    {
        gcs_link_service();
        (void)hal_timer_delay_us(PASS_US);
    }

    uint32_t n = fake_uart_tx_len(HAL_UART_0);
    memcpy(text, fake_uart_tx(HAL_UART_0), n);
    text[n] = '\0';

    printf("       in %u s: HB %u SYS %u GPS %u MAG %u BAR %u RC %u ATT %u MOT %u\n",
           RUN_MS / 1000U, count("$HB,"), count("$SYS,"), count("$GPS,"), count("$MAG,"),
           count("$BAR,"), count("$RC,"), count("$ATT,"), count("$MOT,"));

    /* 2 Hz lines: 20 expected, 10 Hz: 100, 5 Hz: 50; a few late ones allowed. */
    CHECK(count("$HB,")  >= 17U);
    CHECK(count("$SYS,") >= 17U);
    CHECK(count("$GPS,") >= 17U);
    CHECK(count("$MAG,") >= 17U);
    CHECK(count("$BAR,") >= 17U);
    CHECK(count("$RC,")  >= 85U);
    CHECK(count("$ATT,") >= 85U);
    CHECK(count("$MOT,") >= 42U);
    CHECK(strstr(text, "$GPS,3,1,10,") != NULL);
}

int main(void)
{
    fake_uart_reset();
    fake_pwm_reset();
    fake_orch_reset();
    fake_time_set_us(1000000);
    RUN(test_every_line_arrives);
    TEST_MAIN_END();
}
