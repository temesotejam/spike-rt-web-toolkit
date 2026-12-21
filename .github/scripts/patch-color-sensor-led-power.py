#!/usr/bin/env python3
"""Patch the pinned SPIKE-RT checkout with a C/D color-sensor LED pair API.

The API keeps both sensors in RGB_I mode and controls only their H-bridge
supply outputs. It is intentionally specific to the PrimeHub C/D wiring.
"""
from pathlib import Path

ROOT = Path("spike-rt")
DEVICE_C = ROOT / "drivers/spike/pup/pup_device.c"
COLOR_H = ROOT / "drivers/include/spike/pup/colorsensor.h"
PBIO_IODEV_H = ROOT / "external/libpybricks/lib/pbio/include/pbio/iodev.h"
UARTDEV_C = ROOT / "external/libpybricks/lib/pbio/src/uartdev.c"


def replace_once(path: Path, old: str, new: str) -> None:
    text = path.read_text(encoding="utf-8")
    count = text.count(old)
    if count != 1:
        raise RuntimeError(f"{path}: expected exactly one patch anchor, got {count}")
    path.write_text(text.replace(old, new, 1), encoding="utf-8")


# The public API is deliberately pair-only: both sensors must be the PrimeHub
# color sensors connected to ports C and D. This prevents accidental use on
# drive-motor ports or unrelated peripherals.
replace_once(
    COLOR_H,
    "#include <stdint.h>\n#include <spike/pup_device.h>",
    "#include <stdint.h>\n#include <stdbool.h>\n#include <spike/pup_device.h>",
)

api_anchor = "pup_color_rgb_t pup_color_sensor_rgb(pup_device_t *pdev);"
api_decl = api_anchor + """

/**
 * Set the illumination power for the paired PrimeHub color sensors on C and D.
 *
 * This changes only the C/D H-bridge outputs. It does not change the sensors'
 * LUMP mode; callers should keep both sensors in RGB_I mode by reading RGB.
 *
 * @param sensor_c Color sensor connected to PrimeHub port C.
 * @param sensor_d Color sensor connected to PrimeHub port D.
 * @param led_on   true: supply Pin1-positive LED power; false: H-bridge Coast.
 * @return PBIO_SUCCESS on success, otherwise an error.
 *
 * This API is specific to the PrimeHub C/D wiring and is an experimental API.
 */
pbio_error_t pup_color_sensor_led_pair_set(
    pup_device_t *sensor_c,
    pup_device_t *sensor_d,
    bool led_on
);"""
replace_once(COLOR_H, api_anchor, api_decl)

replace_once(
    DEVICE_C,
    "#include <pbdrv/ioport.h>",
    "#include <pbdrv/ioport.h>\n#include <pbdrv/motor_driver.h>\n#include <spike/pup/colorsensor.h>",
)

function_anchor = "pbio_error_t pup_device_setup_motor(pbio_port_id_t port, bool is_servo) {"
function = """/*
 * Experimental paired illumination control for the PrimeHub C/D color sensors.
 *
 * The PrimeHub platform maps H-bridge indices A..F to 0..5. C and D are
 * indices 2 and 3, respectively, and share TIM4. The sensor LUMP power
 * requirement is Pin1-positive, which corresponds to negative motor duty.
 *
 * Do not use the generic motor API on these ports. This function validates
 * both connected device types and exact port assignments before changing
 * either H-bridge.
 */
pbio_error_t pup_color_sensor_led_pair_set(
    pup_device_t *sensor_c,
    pup_device_t *sensor_d,
    bool led_on
) {
    if (sensor_c == NULL || sensor_d == NULL) {
        return PBIO_ERROR_INVALID_ARG;
    }

    pbio_iodev_t *iodev_c = &sensor_c->iodev;
    pbio_iodev_t *iodev_d = &sensor_d->iodev;

    if (iodev_c->info == NULL || iodev_d->info == NULL) {
        return PBIO_ERROR_INVALID_ARG;
    }

    if (iodev_c->info->type_id != PBIO_IODEV_TYPE_ID_SPIKE_COLOR_SENSOR ||
        iodev_d->info->type_id != PBIO_IODEV_TYPE_ID_SPIKE_COLOR_SENSOR ||
        iodev_c->port != PBIO_PORT_ID_C ||
        iodev_d->port != PBIO_PORT_ID_D) {
        return PBIO_ERROR_INVALID_ARG;
    }

    pbdrv_motor_driver_dev_t *driver_c = NULL;
    pbdrv_motor_driver_dev_t *driver_d = NULL;

    pbio_error_t err = pbdrv_motor_driver_get_dev(
        (uint8_t)(PBIO_PORT_ID_C - PBIO_PORT_ID_A), &driver_c);
    if (err != PBIO_SUCCESS) {
        return err;
    }

    err = pbdrv_motor_driver_get_dev(
        (uint8_t)(PBIO_PORT_ID_D - PBIO_PORT_ID_A), &driver_d);
    if (err != PBIO_SUCCESS) {
        return err;
    }

    if (led_on) {
        /* LUMP NEEDS_SUPPLY_PIN1: Pin1 positive, Pin2 negative. */
        err = pbdrv_motor_driver_set_duty_cycle(
            driver_c, -PBDRV_MOTOR_DRIVER_MAX_DUTY);
        if (err != PBIO_SUCCESS) {
            return err;
        }

        err = pbdrv_motor_driver_set_duty_cycle(
            driver_d, -PBDRV_MOTOR_DRIVER_MAX_DUTY);
        if (err != PBIO_SUCCESS) {
            /* Best-effort rollback: do not leave only one sensor powered. */
            pbdrv_motor_driver_coast(driver_c);
            return err;
        }
    } else {
        err = pbdrv_motor_driver_coast(driver_c);
        if (err != PBIO_SUCCESS) {
            return err;
        }

        err = pbdrv_motor_driver_coast(driver_d);
        if (err != PBIO_SUCCESS) {
            /* Best-effort rollback to a common safe state. */
            pbdrv_motor_driver_coast(driver_c);
            return err;
        }
    }

    return PBIO_SUCCESS;
}

"""
replace_once(DEVICE_C, function_anchor, function + function_anchor)

print("Applied experimental PrimeHub C/D color-sensor LED pair API.")


# Instrument the pinned Pybricks UART receiver. Count only valid DATA frames
# for the currently selected mode, and timestamp them in Contiki clock ticks.
# This makes "new frame arrived" distinguishable from repeatedly reading the
# same cached bin_data. It does not change the sensor protocol or sampling rate.
replace_once(
    PBIO_IODEV_H,
    "    uint8_t bin_data[PBIO_IODEV_MAX_DATA_SIZE]  __attribute__((aligned(4)));",
    """    uint8_t bin_data[PBIO_IODEV_MAX_DATA_SIZE]  __attribute__((aligned(4)));
    /* Experimental diagnostics: incremented when a valid frame for the
     * selected mode replaces bin_data. Timestamp uses Contiki clock ticks. */
    volatile uint32_t data_update_count;
    volatile uint32_t data_update_tick;"""
)

replace_once(
    UARTDEV_C,
    """            if (mode == data->new_mode) {
                memcpy(data->iodev.bin_data, data->rx_msg + 1, msg_size - 2);
            }""",
    """            if (mode == data->new_mode) {
                memcpy(data->iodev.bin_data, data->rx_msg + 1, msg_size - 2);
                data->iodev.data_update_tick = (uint32_t)clock_time();
                data->iodev.data_update_count++;
            }"""
)

# Expose read-only diagnostics through the SPIKE-RT PUP API. The function
# validates the pointer and returns a coherent best-effort snapshot.
api_anchor = "pup_color_rgb_t pup_color_sensor_rgb(pup_device_t *pdev);"
replace_once(
    COLOR_H,
    api_anchor,
    api_anchor + """
/**
 * Experimental: read UART receive diagnostics for the selected sensor mode.
 * count increments for each newly received valid DATA frame; tick is the
 * Contiki clock tick of the most recent frame. This does not trigger a read.
 */
pbio_error_t pup_color_sensor_update_info(
    pup_device_t *pdev, uint32_t *count, uint32_t *tick
);"""
)

func_anchor = "pbio_error_t pup_device_setup_motor(pbio_port_id_t port, bool is_servo) {"
func = """/*
 * Experimental read-only UART update diagnostics for color-sensor tests.
 */
pbio_error_t pup_color_sensor_update_info(
    pup_device_t *pdev, uint32_t *count, uint32_t *tick
) {
    if (pdev == NULL || count == NULL || tick == NULL) {
        return PBIO_ERROR_INVALID_ARG;
    }
    *count = pdev->iodev.data_update_count;
    *tick = pdev->iodev.data_update_tick;
    return PBIO_SUCCESS;
}

"""
replace_once(DEVICE_C, func_anchor, func + func_anchor)

print("Applied C/D LED pair API and UART RGB update diagnostics.")
