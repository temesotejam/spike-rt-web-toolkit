/*
 * Color_Sensor_LED_Pair_Test.c
 *
 * Real-device diagnostic for C/D 45605 sensors:
 * - Keep both sensors in RGB_I mode.
 * - Switch only the paired LED supply.
 * - Wait for UART receive counters to advance after each LED transition.
 * - Record receive count/tick, wait latency, and RGB values.
 *
 * Wiring: C=left color sensor, D=right color sensor. A/E motors and B Force
 * are not used. This is a diagnostic, not a line-tracing program.
 */

#include <kernel.h>
#include <stdint.h>
#include <stdbool.h>
#include <t_syslog.h>

#include <spike/pup/colorsensor.h>

#define SENSOR_C                 PBIO_PORT_ID_C
#define SENSOR_D                 PBIO_PORT_ID_D
#define UPDATE_WAIT_TIMEOUT_US   50000U
#define POLL_INTERVAL_US         250U
#define LOG_EVERY_CYCLES         5U

typedef struct {
    pup_color_rgb_t c;
    pup_color_rgb_t d;
    uint32_t c_count;
    uint32_t d_count;
    uint32_t c_tick;
    uint32_t d_tick;
    uint32_t elapsed_us;
    uint32_t c_delta;
    uint32_t d_delta;
} fresh_pair_t;

static pbio_error_t get_update_info(
    pup_device_t *c, pup_device_t *d,
    uint32_t *cc, uint32_t *ct, uint32_t *dc, uint32_t *dt)
{
    pbio_error_t e = pup_color_sensor_update_info(c, cc, ct);
    if (e != PBIO_SUCCESS) return e;
    return pup_color_sensor_update_info(d, dc, dt);
}

/*
 * Change LED state, then wait until BOTH sensors have delivered at least one
 * new UART DATA frame in their currently selected RGB_I mode.
 *
 * The returned elapsed time includes H-bridge command time and UART frame wait.
 * It is a practical latency measurement, not the sensor's exact integration
 * time. Polling can observe the first frame up to POLL_INTERVAL_US late.
 */
static pbio_error_t acquire_fresh_pair(
    pup_device_t *c, pup_device_t *d, bool led_on, fresh_pair_t *out)
{
    uint32_t c_before, d_before, c_tick_before, d_tick_before;
    uint32_t cc, dc, ct, dt;

    if (!c || !d || !out) return PBIO_ERROR_INVALID_ARG;

    pbio_error_t e = get_update_info(
        c, d, &c_before, &c_tick_before, &d_before, &d_tick_before);
    if (e != PBIO_SUCCESS) return e;

    uint32_t start = fch_hrt();
    e = pup_color_sensor_led_pair_set(c, d, led_on);
    if (e != PBIO_SUCCESS) return e;

    bool c_fresh = false, d_fresh = false;
    while ((uint32_t)(fch_hrt() - start) < UPDATE_WAIT_TIMEOUT_US) {
        e = get_update_info(c, d, &cc, &ct, &dc, &dt);
        if (e != PBIO_SUCCESS) return e;
        c_fresh = (cc != c_before);
        d_fresh = (dc != d_before);
        if (c_fresh && d_fresh) break;
        dly_tsk(POLL_INTERVAL_US);
    }

    out->elapsed_us = (uint32_t)(fch_hrt() - start);
    if (!c_fresh || !d_fresh) {
        return PBIO_ERROR_TIMEDOUT;
    }

    /* Read the latest RGB values only after both receive counters advanced. */
    out->c = pup_color_sensor_rgb(c);
    out->d = pup_color_sensor_rgb(d);
    out->c_count = cc;
    out->d_count = dc;
    out->c_tick = ct;
    out->d_tick = dt;
    out->c_delta = cc - c_before;
    out->d_delta = dc - d_before;
    return PBIO_SUCCESS;
}

void Main(intptr_t exinf)
{
    (void)exinf;

    pup_device_t *c = pup_color_sensor_get_device(SENSOR_C);
    pup_device_t *d = pup_color_sensor_get_device(SENSOR_D);
    if (!c || !d) {
        syslog(LOG_ERROR, "UART_DIAG,ERROR,sensor_missing");
        return;
    }

    /* Select RGB_I once. Subsequent reads keep the mode unchanged. */
    (void)pup_color_sensor_rgb(c);
    (void)pup_color_sensor_rgb(d);

    uint32_t cc, dc, ct, dt;
    if (get_update_info(c, d, &cc, &ct, &dc, &dt) != PBIO_SUCCESS) {
        syslog(LOG_ERROR, "UART_DIAG,ERROR,update_info_unavailable");
        return;
    }

    syslog(LOG_NOTICE,
        "UART_DIAG,START,C=C,D=D,initial_count_C=%lu,initial_count_D=%lu",
        (unsigned long)cc, (unsigned long)dc);

    uint32_t cycle = 0;
    while (true) {
        fresh_pair_t on, off;

        pbio_error_t e = acquire_fresh_pair(c, d, true, &on);
        if (e != PBIO_SUCCESS) {
            syslog(LOG_ERROR, "UART_DIAG,ON_TIMEOUT,%d", e);
            pup_color_sensor_led_pair_set(c, d, true);
            return;
        }

        e = acquire_fresh_pair(c, d, false, &off);
        if (e != PBIO_SUCCESS) {
            syslog(LOG_ERROR, "UART_DIAG,OFF_TIMEOUT,%d", e);
            pup_color_sensor_led_pair_set(c, d, true);
            return;
        }

        if ((cycle % LOG_EVERY_CYCLES) == 0U) {
            syslog(LOG_NOTICE,
                "UART_PAIR,%lu,"
                "ON_US,%lu,ON_C_COUNT,%lu,ON_D_COUNT,%lu,"
                "ON_C_TICK,%lu,ON_D_TICK,%lu,"
                "ON_C_RGB,%u,%u,%u,ON_D_RGB,%u,%u,%u,"
                "OFF_US,%lu,OFF_C_COUNT,%lu,OFF_D_COUNT,%lu,"
                "OFF_C_TICK,%lu,OFF_D_TICK,%lu,"
                "OFF_C_RGB,%u,%u,%u,OFF_D_RGB,%u,%u,%u",
                (unsigned long)cycle,
                (unsigned long)on.elapsed_us,
                (unsigned long)on.c_count, (unsigned long)on.d_count,
                (unsigned long)on.c_tick, (unsigned long)on.d_tick,
                (unsigned)on.c.r, (unsigned)on.c.g, (unsigned)on.c.b,
                (unsigned)on.d.r, (unsigned)on.d.g, (unsigned)on.d.b,
                (unsigned long)off.elapsed_us,
                (unsigned long)off.c_count, (unsigned long)off.d_count,
                (unsigned long)off.c_tick, (unsigned long)off.d_tick,
                (unsigned)off.c.r, (unsigned)off.c.g, (unsigned)off.c.b,
                (unsigned)off.d.r, (unsigned)off.d.g, (unsigned)off.d.b);
        }
        cycle++;
    }
}
