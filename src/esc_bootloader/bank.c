#include "bank.h"
#include "am32.h"
#include "bluejay.h"
#include "esc_firmware/update.h"
#include "log.h"
#include "motors.h"
#include "wire.h"
#include <pico/time.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define ESC_BOOTLOADER_ENTRY_MS 2300u
#define ESC_CONNECT_ATTEMPTS 30u
#define ESC_CONNECT_INTERVAL_MS 70u

// Which bootloader last answered on each line, to start its application.
static esc_engine_t engines[NUM_MOTORS];

// What the last scan found, which is what the user saw when they named a board.
static esc_identity_t scanned[NUM_MOTORS];

// Both kinds of application return to their bootloader when DShot stops: AM32 resets
// after two seconds, Bluejay sooner. The bootloader then waits indefinitely while the
// line remains idle high, so all eight can be entered together.
static void enter_bootloaders(void) {
    wire_idle_all();
    esc_firmware_update_send_status(ESC_FIRMWARE_UPDATE_STATUS_ENTERING_BOOTLOADER, UINT8_MAX,
                                    ESC_FIRMWARE_UPDATE_ERROR_NONE, 0);
    sleep_ms(ESC_BOOTLOADER_ENTRY_MS);
}

static void identify(uint8_t motor, esc_identity_t *esc) {
    uint8_t info[WIRE_DEVICE_INFO_SIZE];
    memset(esc, 0, sizeof(*esc));
    uint8_t attempt = 0;
    while (!wire_connect(motor, info)) {
        if (++attempt == ESC_CONNECT_ATTEMPTS) {
            esc->state = ESC_STATE_ABSENT;
            return;
        }
        sleep_ms(ESC_CONNECT_INTERVAL_MS);
    }
    if (!bluejay_identify(motor, info, esc) && !am32_identify(motor, info, esc)) {
        log_warnf("ESC %u bootloader is not supported; device info "
                  "%02X %02X %02X %02X %02X %02X %02X %02X %02X",
                  motor + 1u, info[0], info[1], info[2], info[3], info[4], info[5], info[6],
                  info[7], info[8]);
        esc->state = ESC_STATE_UNSUPPORTED;
    }
    engines[motor] = esc->engine;
}

void esc_bank_scan(void) {
    enter_bootloaders();
    for (uint8_t motor = 0; motor < NUM_MOTORS; ++motor) {
        identify(motor, &scanned[motor]);
        esc_firmware_update_send_esc(motor, &scanned[motor]);
    }
}

void esc_bank_run_all(uint8_t except_motor) {
    for (uint8_t motor = 0; motor < NUM_MOTORS; ++motor) {
        if (motor != except_motor) {
            wire_run(motor, engines[motor] == ESC_ENGINE_BLUEJAY);
        }
    }
}

static bool is_wanted_board(uint8_t motor, const esc_job_t *job, const esc_identity_t *esc) {
    if (job->chosen_by_hand) {
        const esc_identity_t *seen = &scanned[motor];
        if (esc->state != seen->state || esc->chip != seen->chip ||
            strcmp(esc->name, seen->name) != 0) {
            log_warnf("ESC %u is not the one that was found before", motor + 1u);
            return false;
        }
        log_warnf("ESC %u is flashed as a board that was chosen by hand", motor + 1u);
        return true;
    }
    if (esc->state != ESC_STATE_IDENTIFIED) {
        log_warnf("ESC %u did not say which board it is", motor + 1u);
        return false;
    }
    char wanted[ESC_FIRMWARE_BOARD_NAME_SIZE + 1] = {0};
    if (job->engine == ESC_ENGINE_AM32) {
        memcpy(wanted, am32_image_name(job->image, job->image_size), ESC_FIRMWARE_BOARD_NAME_SIZE);
    } else {
        const uint8_t *tag = bluejay_image_tag(job->image, job->image_size);
        if (tag == NULL || !bluejay_read_tag(tag, wanted)) {
            return false;
        }
    }
    if (strcmp(esc->name, wanted) != 0) {
        log_warnf("ESC %u is another board than the firmware is for: \"%s\"", motor + 1u,
                  esc->name);
        return false;
    }
    return true;
}

static bool fits_chip(uint8_t motor, const esc_job_t *job, const esc_identity_t *esc) {
    return job->engine == ESC_ENGINE_AM32 ? am32_fits(esc, job->image_size)
                                          : bluejay_fits(motor, esc, job->image, job->image_size);
}

// Confirms that an ESC may receive the image.
static bool check_motor(uint8_t motor, const esc_job_t *job, esc_identity_t *esc,
                        esc_firmware_update_error_t *error) {
    identify(motor, esc);
    if (esc->state == ESC_STATE_ABSENT) {
        *error = ESC_FIRMWARE_UPDATE_ERROR_BOOTLOADER_CONNECT;
        return false;
    }
    if (esc->state == ESC_STATE_UNSUPPORTED || esc->engine != job->engine ||
        !fits_chip(motor, job, esc)) {
        *error = ESC_FIRMWARE_UPDATE_ERROR_WRONG_TARGET;
        return false;
    }
    if (!is_wanted_board(motor, job, esc)) {
        *error = ESC_FIRMWARE_UPDATE_ERROR_WRONG_BOARD;
        return false;
    }
    return true;
}

static bool flash_motor(uint8_t motor, const esc_job_t *job, esc_firmware_update_error_t *error,
                        bool *modified) {
    // The bank was checked before, but flashing the other ESCs takes minutes in
    // which this one can have been replaced.
    esc_identity_t esc;
    if (!check_motor(motor, job, &esc, error)) {
        return false;
    }
    return job->engine == ESC_ENGINE_AM32
               ? am32_flash(motor, &esc, job->image, job->image_size, error, modified)
               : bluejay_flash(motor, &esc, job->image, job->image_size, error, modified);
}

bool esc_bank_flash(const esc_job_t *job, esc_firmware_update_error_t *error, uint8_t *failed_motor,
                    bool *modified) {
    *modified = false;
    enter_bootloaders();

    // Check every selected ESC before writing the first byte, so that a wrong board
    // or target leaves the whole bank untouched. A slot whose bootloader never
    // answers has no ESC to flash, so it is reported and skipped; each report also
    // keeps the host's status timeout alive.
    uint8_t present = 0;
    for (uint8_t motor = 0; motor < NUM_MOTORS; ++motor) {
        if ((job->motor_mask & (1u << motor)) == 0) {
            continue;
        }
        *failed_motor = motor;
        esc_identity_t esc;
        if (check_motor(motor, job, &esc, error)) {
            present |= (uint8_t)(1u << motor);
        } else if (*error == ESC_FIRMWARE_UPDATE_ERROR_BOOTLOADER_CONNECT) {
            esc_firmware_update_send_status(ESC_FIRMWARE_UPDATE_STATUS_MOTOR_SKIPPED, motor,
                                            ESC_FIRMWARE_UPDATE_ERROR_BOOTLOADER_CONNECT, 0);
        } else {
            return false;
        }
    }
    if (present == 0) {
        *error = ESC_FIRMWARE_UPDATE_ERROR_BOOTLOADER_CONNECT;
        *failed_motor = UINT8_MAX;
        return false;
    }

    for (uint8_t motor = 0; motor < NUM_MOTORS; ++motor) {
        if ((present & (1u << motor)) == 0) {
            continue;
        }
        *failed_motor = motor;
        esc_firmware_update_send_status(ESC_FIRMWARE_UPDATE_STATUS_MOTOR_BEGIN, motor,
                                        ESC_FIRMWARE_UPDATE_ERROR_NONE, 0);
        if (!flash_motor(motor, job, error, modified)) {
            return false;
        }
        esc_firmware_update_send_status(ESC_FIRMWARE_UPDATE_STATUS_MOTOR_DONE, motor,
                                        ESC_FIRMWARE_UPDATE_ERROR_NONE, job->image_size);
    }

    esc_bank_run_all(UINT8_MAX);
    *error = ESC_FIRMWARE_UPDATE_ERROR_NONE;
    *failed_motor = UINT8_MAX;
    return true;
}
