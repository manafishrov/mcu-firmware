#ifndef ESC_BOOTLOADER_BLUEJAY_H
#define ESC_BOOTLOADER_BLUEJAY_H

#include "esc_firmware/update.h"
#include <stdbool.h>
#include <stdint.h>

#define BLUEJAY_TAG_SIZE 16u

// Returns whether the reply comes from a BLHeli bootloader, on any chip.
bool bluejay_is_blheli(const uint8_t *info);

// Recognizes the BLHeli bootloader, which Bluejay and BLHeli_S share, on the chips
// that Bluejay supports, and reads which board it is on.
bool bluejay_identify(uint8_t motor, const uint8_t *info, esc_identity_t *esc);

// Reads the board name out of a layout tag such as "#A_H_05#".
bool bluejay_read_tag(const uint8_t *tag, char *name);

// Returns the layout tag of an image, or NULL if no supported chip has its size.
const uint8_t *bluejay_image_tag(const uint8_t *image, uint16_t image_size);

// Returns whether the ESC's chip can take the image, with a way back at every step.
bool bluejay_fits(uint8_t motor, const esc_identity_t *esc, const uint8_t *image,
                  uint16_t image_size);

// Flashes one ESC, whose chip fits, with the settings in the image. An ESC that loses power on the
// way stays in its bootloader and can be flashed again.
bool bluejay_flash(uint8_t motor, const esc_identity_t *esc, const uint8_t *image,
                   uint16_t image_size, esc_firmware_update_error_t *error, bool *modified);

#endif
