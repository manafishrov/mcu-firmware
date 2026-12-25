#ifndef AM32_BOOTLOADER_H
#define AM32_BOOTLOADER_H

#include "esc_firmware/update.h"
#include <stdbool.h>
#include <stdint.h>

// Flashes every ESC that answers, after confirming that each is the board named
// in the image. The settings page must directly follow the image in flash. An ESC
// that loses power while it is flashed stays in its bootloader and can be flashed
// again. After a failure every ESC is left in its bootloader.
bool am32_bootloader_flash_all(const uint8_t *image, uint16_t image_size,
                               esc_firmware_update_error_t *error, uint8_t *failed_motor,
                               bool *modified);

// Starts the application of every ESC except except_motor, which can be
// UINT8_MAX. Use it after a failure that modified nothing.
void am32_bootloader_run_all(uint8_t except_motor);

#endif
