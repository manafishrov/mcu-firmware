#include "bluejay.h"
#include "esc_firmware/update.h"
#include "log.h"
#include "wire.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define BLUEJAY_SIGNATURE_HIGH 0xE8u
#define BLUEJAY_SETTINGS_SIZE 0x200u
#define BLUEJAY_TAG_OFFSET 0x40u       // in the settings page
#define BLUEJAY_SIGNATURE_OFFSET 0x0Du // in the settings page
#define BLUEJAY_SIGNATURE_SIZE 2u
#define BLUEJAY_LJMP 0x02u
#define BLUEJAY_ERASED 0xFFu // also an instruction that does nothing here
#define BLUEJAY_JUMP_SIZE 3u
#define BLUEJAY_PAGE_ATTEMPTS 3u

// The chip always starts at address 0, and only the application can hand over to the
// bootloader, so an ESC with half an application would be lost. Every image starts
// with a jump to its last three bytes of code, the entry, which jump on to the
// program. The settings page follows directly after the entry.
//
// While an ESC is flashed, its settings page therefore starts with a jump to the
// bootloader, and the entry stays erased. The chip then runs through the erased entry
// into that jump. The entry is written once everything else is verified. No byte is
// written twice without an erase, which these chips do not allow. What remains is a
// power cut during the erase of the entry or the first page, about 5 ms each.
typedef struct {
    uint8_t signature; // low byte
    uint16_t image_size;
    uint16_t page_size;
    uint16_t bootloader;
} bluejay_chip_t;

static const bluejay_chip_t chips[] = {
    {0xB2, 0x1C00, 512, 0x1C00},  // EFM8BB21
    {0xB5, 0x3200, 2048, 0xF000}, // EFM8BB51
};

static uint16_t settings_address(const bluejay_chip_t *chip) {
    return chip->image_size - BLUEJAY_SETTINGS_SIZE;
}

static uint16_t entry_address(const bluejay_chip_t *chip) {
    return settings_address(chip) - BLUEJAY_JUMP_SIZE;
}

static uint16_t entry_page(const bluejay_chip_t *chip) {
    return settings_address(chip) - chip->page_size;
}

static void make_jump(uint16_t target, uint8_t jump[BLUEJAY_JUMP_SIZE]) {
    jump[0] = BLUEJAY_LJMP;
    jump[1] = (uint8_t)(target >> 8);
    jump[2] = (uint8_t)target;
}

// Returns false if the ESC does not answer, which says nothing about the jump.
static bool read_jump(uint8_t motor, uint16_t address, uint16_t target, bool *found) {
    uint8_t stored[BLUEJAY_JUMP_SIZE];
    uint8_t jump[BLUEJAY_JUMP_SIZE];
    make_jump(target, jump);
    if (!wire_read(motor, address, stored, sizeof(stored))) {
        return false;
    }
    *found = memcmp(stored, jump, sizeof(jump)) == 0;
    return true;
}

static bool has_jump(uint8_t motor, uint16_t address, uint16_t target) {
    bool found = false;
    return read_jump(motor, address, target, &found) && found;
}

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

bool bluejay_is_blheli(const uint8_t *info) {
    return info[0] == '4' && info[1] == '7' && info[2] == '1' &&
           (info[3] == 'c' || info[3] == 'd') && info[4] == BLUEJAY_SIGNATURE_HIGH &&
           info[8] == WIRE_ACK;
}

bool bluejay_identify(uint8_t motor, const uint8_t *info, esc_identity_t *esc) {
    const bluejay_chip_t *chip = bluejay_is_blheli(info) ? find_chip(info[5]) : NULL;
    if (chip == NULL) {
        return false;
    }
    esc->engine = ESC_ENGINE_BLUEJAY;
    esc->chip = info[5];
    esc->state = ESC_STATE_UNNAMED;
    uint8_t tag[BLUEJAY_TAG_SIZE];
    if (!wire_read(motor, settings_address(chip) + BLUEJAY_TAG_OFFSET, tag, sizeof(tag))) {
        return true;
    }
    esc->interrupted = has_jump(motor, settings_address(chip), chip->bootloader);
    if (bluejay_read_tag(tag, esc->name)) {
        esc->state = ESC_STATE_IDENTIFIED;
    }
    return true;
}

const uint8_t *bluejay_image_tag(const uint8_t *image, uint16_t image_size) {
    for (size_t i = 0; i < sizeof(chips) / sizeof(chips[0]); ++i) {
        if (chips[i].image_size == image_size) {
            return &image[settings_address(&chips[i]) + BLUEJAY_TAG_OFFSET];
        }
    }
    return NULL;
}

// Returns whether an image is laid out as described above.
static bool image_is_expected(const bluejay_chip_t *chip, const uint8_t *image) {
    uint8_t start[BLUEJAY_JUMP_SIZE];
    make_jump(entry_address(chip), start);
    if (memcmp(image, start, sizeof(start)) != 0 || image[entry_address(chip)] != BLUEJAY_LJMP) {
        return false;
    }
    for (uint16_t at = entry_page(chip); at < entry_address(chip); ++at) {
        if (image[at] != BLUEJAY_ERASED) {
            return false;
        }
    }
    return true;
}

bool bluejay_fits(uint8_t motor, const esc_identity_t *esc, const uint8_t *image,
                  uint16_t image_size) {
    const bluejay_chip_t *chip = find_chip(esc->chip);
    if (chip == NULL || image_size != chip->image_size || !image_is_expected(chip, image)) {
        return false;
    }
    // Other firmware may start in another way. An interrupted flash may have left the
    // first page erased, but only after both jumps to the bootloader were in place.
    if (!has_jump(motor, 0, entry_address(chip)) &&
        !(has_jump(motor, settings_address(chip), chip->bootloader) &&
          has_jump(motor, chip->page_size, chip->bootloader))) {
        log_warnf("ESC %u has no safe way back to its bootloader, so it is not flashed",
                  motor + 1u);
        return false;
    }
    return true;
}

// Erases the page that contains address, and writes data unless it is NULL.
static bool replace_page(uint8_t motor, uint16_t address, const uint8_t *data, uint16_t length,
                         esc_firmware_update_error_t *error) {
    static const uint8_t erased[BLUEJAY_JUMP_SIZE] = {BLUEJAY_ERASED, BLUEJAY_ERASED,
                                                      BLUEJAY_ERASED};
    wire_write_t write = {
        .attempts = 1,
        .leave_erased = data == NULL,
        .ignored_index = WIRE_VERIFY_ALL,
    };
    for (uint8_t attempt = 0; attempt < BLUEJAY_PAGE_ATTEMPTS; ++attempt) {
        bool written = true;
        for (uint16_t offset = 0; written && offset < length; offset += write.length) {
            uint16_t left = length - offset;
            write.address = address + offset;
            write.data = data == NULL ? erased : &data[offset];
            write.length = left < WIRE_CHUNK_SIZE ? left : WIRE_CHUNK_SIZE;
            write.erase = offset == 0;
            written = wire_write(motor, &write, error);
        }
        if (written) {
            return true;
        }
    }
    return false;
}

// The application is complete by now, and loads its defaults unless the settings carry
// their signature. That is written last, so it never uses settings that are half there.
static bool finish_settings(uint8_t motor, const bluejay_chip_t *chip, const uint8_t *image,
                            esc_firmware_update_error_t *error) {
    const uint16_t rest = BLUEJAY_SIGNATURE_OFFSET + BLUEJAY_SIGNATURE_SIZE;
    const struct {
        uint16_t offset;
        uint16_t length;
    } parts[] = {
        {0, BLUEJAY_SIGNATURE_OFFSET},
        {rest, WIRE_CHUNK_SIZE - rest},
        {WIRE_CHUNK_SIZE, WIRE_CHUNK_SIZE},
        {BLUEJAY_SIGNATURE_OFFSET, BLUEJAY_SIGNATURE_SIZE},
    };
    for (uint8_t attempt = 0; attempt < BLUEJAY_PAGE_ATTEMPTS; ++attempt) {
        size_t part = 0;
        for (; part < sizeof(parts) / sizeof(parts[0]); ++part) {
            const wire_write_t write = {
                .address = settings_address(chip) + parts[part].offset,
                .data = &image[settings_address(chip) + parts[part].offset],
                .length = parts[part].length,
                .attempts = 1,
                .erase = part == 0,
                .ignored_index = WIRE_VERIFY_ALL,
            };
            if (!wire_write(motor, &write, error)) {
                break;
            }
        }
        if (part == sizeof(parts) / sizeof(parts[0])) {
            return true;
        }
    }
    return false;
}

// Makes the ESC start in its bootloader until its entry is written.
static bool hold_motor(uint8_t motor, const bluejay_chip_t *chip, const uint8_t *image,
                       esc_firmware_update_error_t *error) {
    uint16_t settings = settings_address(chip);
    bool found = false;
    // Both jumps may be what brings the ESC back already, so never erase one that is
    // there, or could be.
    *error = ESC_FIRMWARE_UPDATE_ERROR_VERIFY;
    if (!read_jump(motor, settings, chip->bootloader, &found)) {
        return false;
    }
    if (!found) {
        // The old application still works without settings, and uses its defaults.
        uint8_t page[WIRE_CHUNK_SIZE];
        memset(page, BLUEJAY_ERASED, sizeof(page));
        make_jump(chip->bootloader, page);
        memcpy(&page[BLUEJAY_TAG_OFFSET], &image[settings + BLUEJAY_TAG_OFFSET], BLUEJAY_TAG_SIZE);
        if (!replace_page(motor, settings, page, sizeof(page), error)) {
            return false;
        }
    }
    if (!replace_page(motor, entry_address(chip), NULL, BLUEJAY_JUMP_SIZE, error)) {
        return false;
    }
    // While the first page is erased, the chip runs through it into the second.
    if (!read_jump(motor, chip->page_size, chip->bootloader, &found)) {
        *error = ESC_FIRMWARE_UPDATE_ERROR_VERIFY;
        return false;
    }
    if (!found) {
        uint8_t jump[BLUEJAY_JUMP_SIZE];
        make_jump(chip->bootloader, jump);
        return replace_page(motor, chip->page_size, jump, sizeof(jump), error);
    }
    return true;
}

static void report_progress(uint8_t motor, uint16_t written) {
    esc_firmware_update_send_status(ESC_FIRMWARE_UPDATE_STATUS_MOTOR_BEGIN, motor,
                                    ESC_FIRMWARE_UPDATE_ERROR_NONE, written);
}

bool bluejay_flash(uint8_t motor, const esc_identity_t *esc, const uint8_t *image,
                   uint16_t image_size, esc_firmware_update_error_t *error, bool *modified) {
    const bluejay_chip_t *chip = find_chip(esc->chip);
    *modified = true;
    if (!hold_motor(motor, chip, image, error)) {
        return false;
    }
    for (uint16_t page = 0; page < entry_page(chip); page += chip->page_size) {
        if (!replace_page(motor, page, &image[page], chip->page_size, error)) {
            return false;
        }
        report_progress(motor, page + chip->page_size);
    }
    uint16_t entry = entry_address(chip);
    if (!replace_page(motor, entry, &image[entry], BLUEJAY_JUMP_SIZE, error) ||
        !finish_settings(motor, chip, image, error)) {
        return false;
    }
    report_progress(motor, image_size);
    return true;
}
