#include "am32.h"
#include "esc_firmware/update.h"
#include "wire.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define AM32_BOOTLOADER_PROTOCOL_MIN 1u
// Every AM32 image ends with its board name, padded with zeros. It is the only
// thing that tells apart boards with the same chip but other pins or dead time.
#define AM32_BOARD_NAME_SIZE 32u
// The bootloader starts the application only if the first settings byte is 0x01.
// The flasher therefore locks an ESC before it changes the application, by
// clearing that byte, and unlocks it once everything is verified. The lock also
// keeps the board name, in bytes the application does not use, because the name in
// the image is erased on the way. An ESC that loses power at any point stays in
// its bootloader and can still say which board it is.
#define AM32_SETTINGS_SIZE 256u
#define AM32_SETTINGS_START 0u
#define AM32_SETTINGS_VERSION 1u
#define AM32_SETTINGS_BOOTLOADER_VERSION 2u // the bootloader fills this in itself
#define AM32_SETTINGS_AUTO_ADVANCE 47u      // last setting that is never 0xFF
#define AM32_SETTINGS_LOCK_NAME 224u
#define AM32_START_ALLOWED 0x01u
#define AM32_START_LOCKED 0x00u

typedef struct {
    uint8_t code; // flash size code in the bootloader's reply
    uint16_t application;
    uint16_t settings;
} am32_layout_t;

// Every layout we build images for. The 128 KB layouts shift their addresses, and
// no supported board uses them.
static const am32_layout_t layouts[] = {
    {0x1F, 0x1000, 0x7C00}, // 32 KB: E230, F031, F051, F421
    {0x35, 0x1000, 0xF800}, // 64 KB: F415, G031, G071, G431, L431, V203
    {0x15, 0x4000, 0xE000}, // 64 KB with 8 KB sectors: A153
#ifdef ESC_BOOTLOADER_TEST
    {0x7E, 0x1000, 0x1800}, // keeps simulated flashes short
#endif
};

static const am32_layout_t *find_layout(uint8_t code) {
    for (size_t i = 0; i < sizeof(layouts) / sizeof(layouts[0]); ++i) {
        if (layouts[i].code == code) {
            return &layouts[i];
        }
    }
    return NULL;
}

// Copies a name if it is printable and terminated.
static bool copy_name(const uint8_t *stored, char *name) {
    uint8_t length = 0;
    while (length < AM32_BOARD_NAME_SIZE && stored[length] > ' ' && stored[length] <= '~') {
        length++;
    }
    if (length == 0 || length == AM32_BOARD_NAME_SIZE || stored[length] != 0) {
        return false;
    }
    memcpy(name, stored, length);
    name[length] = 0;
    return true;
}

// The name is the last part of the lock to be written, so it proves that the
// settings before it are complete.
static bool lock_name(const uint8_t *settings, char *name) {
    return settings[AM32_SETTINGS_START] == AM32_START_LOCKED &&
           copy_name(&settings[AM32_SETTINGS_LOCK_NAME], name);
}

bool am32_identify(uint8_t motor, const uint8_t *info, esc_identity_t *esc) {
    if (info[0] != '4' || info[1] != '7' || info[2] != '1' || info[8] != WIRE_ACK ||
        info[7] < AM32_BOOTLOADER_PROTOCOL_MIN) {
        return false;
    }
    const am32_layout_t *layout = find_layout(info[4]);
    if (layout == NULL) {
        return false;
    }
    esc->engine = ESC_ENGINE_AM32;
    esc->chip = info[4];
    esc->state = ESC_STATE_UNNAMED;
    uint8_t settings[AM32_SETTINGS_SIZE];
    uint8_t stored[AM32_BOARD_NAME_SIZE];
    if (!wire_read(motor, layout->settings, settings, sizeof(settings)) ||
        !wire_read(motor, (uint16_t)(layout->settings - AM32_BOARD_NAME_SIZE), stored,
                   sizeof(stored))) {
        return true;
    }
    esc->interrupted = settings[AM32_SETTINGS_START] == AM32_START_LOCKED;
    if (lock_name(settings, esc->name) || copy_name(stored, esc->name)) {
        esc->state = ESC_STATE_IDENTIFIED;
    }
    return true;
}

bool am32_fits(const esc_identity_t *esc, uint16_t image_size) {
    const am32_layout_t *layout = find_layout(esc->chip);
    return layout != NULL && image_size == layout->settings - layout->application;
}

const uint8_t *am32_image_name(const uint8_t *image, uint16_t image_size) {
    return &image[image_size - AM32_BOARD_NAME_SIZE];
}

static bool write_application(uint8_t motor, uint16_t address, const uint8_t *data,
                              esc_firmware_update_error_t *error) {
    const wire_write_t write = {
        .address = address,
        .data = data,
        .length = WIRE_CHUNK_SIZE,
        .attempts = WIRE_PROGRAM_ATTEMPTS,
        .resend_payload = true,
        .ignored_index = WIRE_VERIFY_ALL,
    };
    return wire_write(motor, &write, error);
}

static bool write_settings(uint8_t motor, uint16_t address, const uint8_t *settings,
                           esc_firmware_update_error_t *error) {
    const wire_write_t write = {
        .address = address,
        .data = settings,
        .length = AM32_SETTINGS_SIZE,
        .attempts = WIRE_PROGRAM_ATTEMPTS,
        .resend_payload = true,
        .ignored_index = AM32_SETTINGS_BOOTLOADER_VERSION,
    };
    return wire_write(motor, &write, error);
}

// Settings are written in ascending order, so a power cut leaves the rest erased.
static bool settings_complete(const uint8_t *settings) {
    return settings[AM32_SETTINGS_START] == AM32_START_ALLOWED &&
           settings[AM32_SETTINGS_AUTO_ADVANCE] != 0xFFu;
}

// Stops the bootloader from starting the application, and leaves the settings to
// restore afterwards in settings.
static bool lock_motor(uint8_t motor, uint16_t address, const uint8_t *name, uint8_t *settings,
                       esc_firmware_update_error_t *error, bool *modified) {
    char wanted[AM32_BOARD_NAME_SIZE + 1u];
    char locked[AM32_BOARD_NAME_SIZE + 1u];
    if (!copy_name(name, wanted)) {
        *error = ESC_FIRMWARE_UPDATE_ERROR_INVALID_IMAGE;
        return false;
    }
    bool was_locked = lock_name(settings, locked);
    if (was_locked && strcmp(locked, wanted) == 0) {
        // Interrupted earlier. Writing the lock again could lose its name.
        return true;
    }
    if (!was_locked && !settings_complete(settings)) {
        // Version 0 makes the application load its defaults.
        memset(settings, 0xFF, AM32_SETTINGS_SIZE);
        settings[AM32_SETTINGS_VERSION] = 0;
    }
    settings[AM32_SETTINGS_START] = AM32_START_LOCKED;
    memcpy(&settings[AM32_SETTINGS_LOCK_NAME], name, AM32_BOARD_NAME_SIZE);
    // A failed program command may still have changed flash. Mark the bank unsafe
    // before issuing the first write, not after its ACK.
    *modified = true;
    return write_settings(motor, address, settings, error);
}

static bool unlock_motor(uint8_t motor, uint16_t address, uint8_t *settings,
                         esc_firmware_update_error_t *error) {
    settings[AM32_SETTINGS_START] = AM32_START_ALLOWED;
    memset(&settings[AM32_SETTINGS_LOCK_NAME], 0xFF, AM32_BOARD_NAME_SIZE);
    return write_settings(motor, address, settings, error);
}

bool am32_flash(uint8_t motor, const esc_identity_t *esc, const uint8_t *image, uint16_t image_size,
                esc_firmware_update_error_t *error, bool *modified) {
    const am32_layout_t *layout = find_layout(esc->chip);
    uint8_t settings[AM32_SETTINGS_SIZE];
    if (!wire_read(motor, layout->settings, settings, sizeof(settings))) {
        *error = ESC_FIRMWARE_UPDATE_ERROR_WRONG_BOARD;
        return false;
    }
    if (!lock_motor(motor, layout->settings, am32_image_name(image, image_size), settings, error,
                    modified)) {
        return false;
    }
    *modified = true;
    for (uint16_t offset = 0; offset < image_size; offset += WIRE_CHUNK_SIZE) {
        if (!write_application(motor, (uint16_t)(layout->application + offset), &image[offset],
                               error)) {
            return false;
        }
        esc_firmware_update_send_status(ESC_FIRMWARE_UPDATE_STATUS_MOTOR_BEGIN, motor,
                                        ESC_FIRMWARE_UPDATE_ERROR_NONE,
                                        (uint32_t)offset + WIRE_CHUNK_SIZE);
    }
    return unlock_motor(motor, layout->settings, settings, error);
}
