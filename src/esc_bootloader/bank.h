#ifndef ESC_BOOTLOADER_BANK_H
#define ESC_BOOTLOADER_BANK_H

#include "esc_firmware/update.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    const uint8_t *image;
    uint16_t image_size;
    esc_engine_t engine;
    bool chosen_by_hand; // the user, not the ESC, named the board
    uint8_t motor_mask;
} esc_job_t;

// Reports what every ESC is and leaves them in their bootloaders.
void esc_bank_scan(void);

// Flashes the selected ESCs that answer, after confirming that each is the board the
// image is for. An ESC that loses power on the way can be flashed again. After a
// failure every ESC is left in its bootloader.
bool esc_bank_flash(const esc_job_t *job, esc_firmware_update_error_t *error, uint8_t *failed_motor,
                    bool *modified);

// Starts the application of every ESC except except_motor, which can be UINT8_MAX.
void esc_bank_run_all(uint8_t except_motor);

#endif
