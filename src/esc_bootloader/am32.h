#ifndef ESC_BOOTLOADER_AM32_H
#define ESC_BOOTLOADER_AM32_H

#include "esc_firmware/update.h"
#include <stdbool.h>
#include <stdint.h>

// Recognizes an AM32 bootloader by its reply and reads which board it is on.
bool am32_identify(uint8_t motor, const uint8_t *info, esc_identity_t *esc);

// Returns whether an image of this size belongs in the ESC's chip.
bool am32_fits(const esc_identity_t *esc, uint16_t image_size);

// Returns the name of the board an image is for, padded with zeros.
const uint8_t *am32_image_name(const uint8_t *image, uint16_t image_size);

// Flashes one ESC, whose chip fits, and keeps its settings. An ESC that loses power on the way
// stays in its bootloader, still knows its board, and can be flashed again.
bool am32_flash(uint8_t motor, const esc_identity_t *esc, const uint8_t *image, uint16_t image_size,
                esc_firmware_update_error_t *error, bool *modified);

#endif
