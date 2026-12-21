/*
 * Color_Sensor_LED_Pair_Test.c
 *
 * Experimental test for the PrimeHub C/D synchronized color-sensor LED power API.
 * Wiring:
 *   C: left SPIKE color sensor
 *   D: right SPIKE color sensor
 *
 * This first test deliberately uses a slow 500 ms ON / 500 ms OFF interval.
 * It verifies that RGB_I reads continue while the H-bridge LED supply is
 * switched. It is not yet a 50 Hz timing benchmark.
 */

#include <kernel.h>
#include <stdint.h>
#include <stdbool.h>
#include <t_syslog.h>

#include <spike/pup/colorsensor.h>

#define LEFT_COLOR_SENSOR   PBIO_PORT_ID_C
#define RIGHT_COLOR_SENSOR  PBIO_PORT_ID_D
#define SAMPLE_PERIOD_US    10000U
#define STATE_HOLD_US       500000U
#define LOG_EVERY_SAMPLES   10U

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

    bool led_on = true;
    uint32_t state_id = 0;

    syslog(LOG_NOTICE, "LED pair test started: C/D, RGB_I kept active.");

    while (true) {
        pbio_error_t err = pup_color_sensor_led_pair_set(
            sensor_c, sensor_d, led_on);

        if (err != PBIO_SUCCESS) {
            syslog(LOG_ERROR, "LED pair control failed: %d", err);
            return;
        }

        syslog(LOG_NOTICE, "LED_PAIR,%lu,%s",
            (unsigned long)state_id, led_on ? "ON" : "OFF");

        const uint32_t samples_per_state =
            STATE_HOLD_US / SAMPLE_PERIOD_US;

        for (uint32_t i = 0; i < samples_per_state; i++) {
            pup_color_rgb_t rgb_c = pup_color_sensor_rgb(sensor_c);
            pup_color_rgb_t rgb_d = pup_color_sensor_rgb(sensor_d);

            if ((i % LOG_EVERY_SAMPLES) == 0U) {
                syslog(LOG_NOTICE,
                    "RGB,%lu,%lu,%u,%u,%u,%u,%u,%u",
                    (unsigned long)state_id,
                    (unsigned long)(i * SAMPLE_PERIOD_US / 1000U),
                    (unsigned)rgb_c.r,
                    (unsigned)rgb_c.g,
                    (unsigned)rgb_c.b,
                    (unsigned)rgb_d.r,
                    (unsigned)rgb_d.g,
                    (unsigned)rgb_d.b);
            }

            dly_tsk(SAMPLE_PERIOD_US);
        }

        led_on = !led_on;
        state_id++;
    }
}
