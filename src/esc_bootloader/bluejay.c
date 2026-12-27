#include "bluejay.h"
#include "esc_firmware/update.h"
#include "log.h"
#include "wire.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define BLUEJAY_SIGNATURE_HIGH 0xE8u
#define BLUEJAY_TAG_FROM_END 0x1C0u
#define BLUEJAY_LJMP 0x02u
#define BLUEJAY_NOP 0x00u    // NOP
#define BLUEJAY_ERASED 0xFFu // MOV R7, A
#define BLUEJAY_JUMP_SIZE 3u

// The chip always starts at address 0, so only the application can hand over to the
// bootloader, and an ESC with half an application would be lost. While it is
// flashed, the jump at address 0 therefore leads to the last three bytes before the
// bootloader, which do nothing, and on into the bootloader. That address differs
// from the application's only in bits that are 1 instead of 0. Flash bits can be
// cleared without an erase, so writing one byte at the end switches to the finished
// application, with nothing in between.
typedef struct {
    uint8_t signature; // low byte
    uint16_t image_size;
    uint16_t page_size;
    uint16_t bootloader;
    uint8_t start[BLUEJAY_JUMP_SIZE]; // jump at address 0 of every image
    uint8_t held_high;                // high byte of the jump while flashing
} bluejay_chip_t;

static const bluejay_chip_t chips[] = {
    {0xB2, 0x1C00, 512, 0x1C00, {BLUEJAY_LJMP, 0x19, 0xFD}, 0x1B},  // EFM8BB21
    {0xB5, 0x3200, 2048, 0xF000, {BLUEJAY_LJMP, 0x2F, 0xFD}, 0xEF}, // EFM8BB51
};

static const bluejay_chip_t *find_chip(uint8_t signature) {
    for (size_t i = 0; i < sizeof(chips) / sizeof(chips[0]); ++i) {
        if (chips[i].signature == signature) {
            return &chips[i];
        }
    }
    return NULL;
}

bool bluejay_read_tag(const uint8_t *tag, char *name) {
    uint8_t end = 1;
    while (end < BLUEJAY_TAG_SIZE && tag[end] > ' ' && tag[end] <= '~' && tag[end] != '#') {
        end++;
    }
    if (tag[0] != '#' || end == 1 || end == BLUEJAY_TAG_SIZE || tag[end] != '#') {
        return false;
    }
    memcpy(name, &tag[1], end - 1u);
    name[end - 1u] = 0;
    return true;
}

bool bluejay_identify(uint8_t motor, const uint8_t *info, esc_identity_t *esc) {
    if (info[0] != '4' || info[1] != '7' || info[2] != '1' || (info[3] != 'c' && info[3] != 'd') ||
        info[4] != BLUEJAY_SIGNATURE_HIGH || info[8] != WIRE_ACK) {
        return false;
    }
    const bluejay_chip_t *chip = find_chip(info[5]);
    if (chip == NULL) {
        return false;
    }
    esc->engine = ESC_ENGINE_BLUEJAY;
    esc->chip = info[5];
    esc->state = ESC_STATE_UNNAMED;
    uint8_t start[BLUEJAY_JUMP_SIZE];
    uint8_t tag[BLUEJAY_TAG_SIZE];
    if (!wire_read(motor, 0, start, sizeof(start)) ||
        !wire_read(motor, (uint16_t)(chip->image_size - BLUEJAY_TAG_FROM_END), tag, sizeof(tag))) {
        return true;
    }
    esc->interrupted = memcmp(start, chip->start, sizeof(start)) != 0;
    if (bluejay_read_tag(tag, esc->name)) {
        esc->state = ESC_STATE_IDENTIFIED;
    }
    return true;
}

const uint8_t *bluejay_image_tag(const uint8_t *image, uint16_t image_size) {
    for (size_t i = 0; i < sizeof(chips) / sizeof(chips[0]); ++i) {
        if (chips[i].image_size == image_size) {
            return &image[image_size - BLUEJAY_TAG_FROM_END];
        }
    }
    return NULL;
}

static bool write_flash(uint8_t motor, uint16_t address, const uint8_t *data, uint16_t length,
                        bool erase, esc_firmware_update_error_t *error) {
    const wire_write_t write = {
        .address = address,
        .data = data,
        .length = length,
        .erase = erase,
        .ignored_index = WIRE_VERIFY_ALL,
    };
    return wire_write(motor, &write, error);
}

// Confirms by reading that the jump used while flashing ends in the bootloader.
static bool leads_to_bootloader(uint8_t motor, const bluejay_chip_t *chip) {
    uint8_t landing[BLUEJAY_JUMP_SIZE];
    uint16_t address = (uint16_t)((uint16_t)(chip->held_high << 8) | chip->start[2]);
    if (!wire_read(motor, address, landing, sizeof(landing))) {
        return false;
    }
    for (size_t i = 0; i < sizeof(landing); ++i) {
        if (landing[i] != BLUEJAY_NOP && landing[i] != BLUEJAY_ERASED) {
            return false;
        }
    }
    return true;
}

bool bluejay_fits(uint8_t motor, const esc_identity_t *esc, const uint8_t *image,
                  uint16_t image_size) {
    const bluejay_chip_t *chip = find_chip(esc->chip);
    if (chip == NULL || image_size != chip->image_size ||
        memcmp(image, chip->start, sizeof(chip->start)) != 0) {
        return false;
    }
    if (!leads_to_bootloader(motor, chip)) {
        log_warnf("ESC %u has no safe way back to its bootloader, so it is not flashed",
                  motor + 1u);
        return false;
    }
    return true;
}

// Returns whether an interrupted flash of the same image already holds the ESC. The
// rest of its first page may still be erased.
static bool is_held(uint8_t motor, const bluejay_chip_t *chip, const uint8_t *image) {
    for (uint16_t offset = 0; offset < chip->page_size; offset += WIRE_CHUNK_SIZE) {
        uint8_t stored[WIRE_CHUNK_SIZE];
        if (!wire_read(motor, offset, stored, sizeof(stored))) {
            return false;
        }
        for (uint16_t i = 0; i < WIRE_CHUNK_SIZE; ++i) {
            uint16_t at = offset + i;
            uint8_t wanted = at == 1 ? chip->held_high : image[at];
            if (stored[i] != wanted && (at < BLUEJAY_JUMP_SIZE || stored[i] != BLUEJAY_ERASED)) {
                return false;
            }
        }
    }
    return true;
}

// Makes the ESC start in its bootloader until release_motor. Until the first page is
// replaced, which takes about 20 ms, losing power can leave an ESC that needs a
// programmer. A retry therefore never erases a first page that is already right.
static bool hold_motor(uint8_t motor, const bluejay_chip_t *chip, const uint8_t *image,
                       esc_firmware_update_error_t *error, bool *modified) {
    const uint8_t jump[BLUEJAY_JUMP_SIZE] = {BLUEJAY_LJMP, (uint8_t)(chip->bootloader >> 8),
                                             (uint8_t)chip->bootloader};
    uint8_t second_page[BLUEJAY_JUMP_SIZE];
    uint8_t first[WIRE_CHUNK_SIZE];
    memcpy(first, image, sizeof(first));
    first[1] = chip->held_high;
    if (is_held(motor, chip, image)) {
        *modified = true;
        return write_flash(motor, 0, first, sizeof(first), false, error);
    }
    // The chip runs through an erased first page, to this jump.
    if (!wire_read(motor, chip->page_size, second_page, sizeof(second_page)) ||
        memcmp(second_page, jump, sizeof(jump)) != 0) {
        *modified = true;
        if (!write_flash(motor, chip->page_size, jump, sizeof(jump), true, error)) {
            return false;
        }
    }
    *modified = true;
    return write_flash(motor, 0, first, sizeof(first), true, error);
}

static bool release_motor(uint8_t motor, const bluejay_chip_t *chip,
                          esc_firmware_update_error_t *error) {
    return write_flash(motor, 1, &chip->start[1], 1, false, error);
}

bool bluejay_flash(uint8_t motor, const esc_identity_t *esc, const uint8_t *image,
                   uint16_t image_size, esc_firmware_update_error_t *error, bool *modified) {
    const bluejay_chip_t *chip = find_chip(esc->chip);
    if (!hold_motor(motor, chip, image, error, modified)) {
        return false;
    }
    for (uint16_t offset = WIRE_CHUNK_SIZE; offset < image_size; offset += WIRE_CHUNK_SIZE) {
        if (!write_flash(motor, offset, &image[offset], WIRE_CHUNK_SIZE,
                         offset % chip->page_size == 0, error)) {
            return false;
        }
        esc_firmware_update_send_status(ESC_FIRMWARE_UPDATE_STATUS_MOTOR_BEGIN, motor,
                                        ESC_FIRMWARE_UPDATE_ERROR_NONE,
                                        (uint32_t)offset + WIRE_CHUNK_SIZE);
    }
    return release_motor(motor, chip, error);
}
