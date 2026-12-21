/*
 * Color_Sensor_LED_Pair_Test.c
 *
 * Experimental C/D paired maimai-style acquisition for SPIKE Prime 45605.
 *
 * Wiring:
 *   B: Force sensor (not used by this diagnostic)
 *   C: left color sensor
 *   D: right color sensor
 *
 * One acquisition pair:
 *   1. C/D LED supply ON, wait 10 ms, read both RGB values.
 *   2. C/D LED supply OFF, wait 10 ms, read both RGB values.
 *   3. Compute signed ON-OFF RGB differences for each sensor.
 *   4. Restore LED supply ON for the next pair.
 *
 * The 10 ms waits are an initial experiment setting based on the sensor's
 * nominal 100 Hz update rate. They do not guarantee that a fresh conversion
 * has completed; timestamps and repeated-value analysis are required.
 */

#include <kernel.h>
#include <stdint.h>
#include <stdbool.h>
#include <t_syslog.h>

#include <spike/pup/colorsensor.h>

#define LEFT_COLOR_SENSOR       PBIO_PORT_ID_C
#define RIGHT_COLOR_SENSOR      PBIO_PORT_ID_D
#define SENSOR_SETTLE_US        10000U
#define LOG_EVERY_PAIRS         5U

typedef struct {
    pup_color_rgb_t c_on;
    pup_color_rgb_t d_on;
    pup_color_rgb_t c_off;
    pup_color_rgb_t d_off;
    int16_t c_diff_r;
    int16_t c_diff_g;
    int16_t c_diff_b;
    int16_t d_diff_r;
    int16_t d_diff_g;
    int16_t d_diff_b;
} color_pair_sample_t;

/*
 * Acquire one complete paired sample.
 *
 * This is intentionally specific to the PrimeHub C/D arrangement. The
 * correction values are signed ON-OFF differences; do not clamp negatives
 * during diagnostics because they help reveal noise, stale data, or scaling
 * problems.
 *
 * Expected ideal timing: 10 ms ON + 10 ms OFF = 20 ms per pair (50 Hz).
 * Actual period will be longer if API execution or task scheduling takes time.
 */
static pbio_error_t acquire_color_pair(
    pup_device_t *sensor_c,
    pup_device_t *sensor_d,
    color_pair_sample_t *sample)
{
    if (sensor_c == NULL || sensor_d == NULL || sample == NULL) {
        return PBIO_ERROR_INVALID_ARG;
    }

    pbio_error_t err = pup_color_sensor_led_pair_set(
        sensor_c, sensor_d, true);
    if (err != PBIO_SUCCESS) {
        return err;
    }

    dly_tsk(SENSOR_SETTLE_US);
    sample->c_on = pup_color_sensor_rgb(sensor_c);
    sample->d_on = pup_color_sensor_rgb(sensor_d);

    err = pup_color_sensor_led_pair_set(sensor_c, sensor_d, false);
    if (err != PBIO_SUCCESS) {
        /* Best effort: restore the normal illuminated state on failure. */
        pup_color_sensor_led_pair_set(sensor_c, sensor_d, true);
        return err;
    }

    dly_tsk(SENSOR_SETTLE_US);
    sample->c_off = pup_color_sensor_rgb(sensor_c);
    sample->d_off = pup_color_sensor_rgb(sensor_d);

    sample->c_diff_r = (int16_t)sample->c_on.r - (int16_t)sample->c_off.r;
    sample->c_diff_g = (int16_t)sample->c_on.g - (int16_t)sample->c_off.g;
    sample->c_diff_b = (int16_t)sample->c_on.b - (int16_t)sample->c_off.b;

    sample->d_diff_r = (int16_t)sample->d_on.r - (int16_t)sample->d_off.r;
    sample->d_diff_g = (int16_t)sample->d_on.g - (int16_t)sample->d_off.g;
    sample->d_diff_b = (int16_t)sample->d_on.b - (int16_t)sample->d_off.b;

    /* Leave both LEDs ON between pairs, ready for the next ON measurement. */
    return pup_color_sensor_led_pair_set(sensor_c, sensor_d, true);
}

void Main(intptr_t exinf)
{
    (void)exinf;

    pup_device_t *sensor_c = pup_color_sensor_get_device(LEFT_COLOR_SENSOR);
    pup_device_t *sensor_d = pup_color_sensor_get_device(RIGHT_COLOR_SENSOR);

    if (sensor_c == NULL || sensor_d == NULL) {
        syslog(LOG_ERROR, "LED pair test: C/D color sensor not found.");
        return;
    }

    /* Initialize/confirm RGB_I mode before controlling the LED supply. */
    (void)pup_color_sensor_rgb(sensor_c);
    (void)pup_color_sensor_rgb(sensor_d);

    syslog(LOG_NOTICE,
        "LED pair acquisition started: C/D, 10ms ON + 10ms OFF target.");

    uint32_t pair_count = 0;
    while (true) {
        color_pair_sample_t sample;
        const uint32_t pair_start_hrt = fch_hrt();
        pbio_error_t err = acquire_color_pair(sensor_c, sensor_d, &sample);
        const uint32_t pair_elapsed_us = (uint32_t)(fch_hrt() - pair_start_hrt);

        if (err != PBIO_SUCCESS) {
            syslog(LOG_ERROR, "LED pair acquisition failed: %d", err);
            pup_color_sensor_led_pair_set(sensor_c, sensor_d, true);
            return;
        }

        if ((pair_count % LOG_EVERY_PAIRS) == 0U) {
            syslog(LOG_NOTICE,
                "PAIR,%lu,%lu,"
                "C_ON,%u,%u,%u,C_OFF,%u,%u,%u,C_D,%d,%d,%d,"
                "D_ON,%u,%u,%u,D_OFF,%u,%u,%u,D_D,%d,%d,%d",
                (unsigned long)pair_count,
                (unsigned long)pair_elapsed_us,
                (unsigned)sample.c_on.r, (unsigned)sample.c_on.g, (unsigned)sample.c_on.b,
                (unsigned)sample.c_off.r, (unsigned)sample.c_off.g, (unsigned)sample.c_off.b,
                (int)sample.c_diff_r, (int)sample.c_diff_g, (int)sample.c_diff_b,
                (unsigned)sample.d_on.r, (unsigned)sample.d_on.g, (unsigned)sample.d_on.b,
                (unsigned)sample.d_off.r, (unsigned)sample.d_off.g, (unsigned)sample.d_off.b,
                (int)sample.d_diff_r, (int)sample.d_diff_g, (int)sample.d_diff_b);
        }

        pair_count++;
    }
}
