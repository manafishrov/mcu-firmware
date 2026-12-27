#ifndef ESC_BOOTLOADER_WIRE_H
#define ESC_BOOTLOADER_WIRE_H

#include "esc_firmware/update.h"
#include <stdbool.h>
#include <stdint.h>

// The one-wire protocol that the AM32 and BLHeli bootloaders share: 19200 baud on
// the motor signal line, with the same commands and checksums.

#define WIRE_CHUNK_SIZE 256u
#define WIRE_PROGRAM_ATTEMPTS 3u
#define WIRE_DEVICE_INFO_SIZE 9u
#define WIRE_ACK 0x30u
#define WIRE_VERIFY_ALL UINT16_MAX

typedef struct {
    uint16_t address;
    const uint8_t *data;
    uint16_t length;
    uint8_t attempts;       // More than 1 only if the bytes can be written over.
    bool erase;             // Erase the page first. The AM32 bootloader does so by itself.
    bool leave_erased;      // Do not write data, which is then what erased flash reads.
    bool resend_payload;    // After a damaged payload the bootloader waits for another one.
    uint16_t ignored_index; // A byte the ESC changes itself, or WIRE_VERIFY_ALL.
} wire_write_t;

void wire_idle_all(void);

// Introduces the Pico to a waiting bootloader of either kind and returns its reply.
bool wire_connect(uint8_t motor, uint8_t info[WIRE_DEVICE_INFO_SIZE]);

bool wire_read(uint8_t motor, uint16_t address, uint8_t *data, uint16_t length);

// Writes up to one chunk and reads it back, logging each failed attempt.
bool wire_write(uint8_t motor, const wire_write_t *write, esc_firmware_update_error_t *error);

// Starts the application. The two bootloaders disagree on how: what starts AM32
// restarts the BLHeli bootloader, which leaves by itself once DShot returns.
void wire_run(uint8_t motor, bool blheli);

#endif
