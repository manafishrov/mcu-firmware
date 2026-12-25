#include "bootloader.h"
#include "esc_firmware/update.h"
#include "log.h"
#include "motors.h"
#include <hardware/gpio.h>
#include <hardware/sync.h>
#include <hardware/timer.h>
#include <pico/platform.h>
#include <pico/platform/sections.h>
#include <pico/time.h>
#include <pico/types.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define AM32_BIT_TIME_US 52u
#define AM32_HALF_BIT_TIME_US 26u
#define AM32_BYTE_TIME_US (10u * AM32_BIT_TIME_US)
#define AM32_ACK 0x30u
#define AM32_BAD_CRC 0xC2u
#define AM32_COMMAND_RUN 0x00u
#define AM32_COMMAND_PROGRAM_FLASH 0x01u
#define AM32_COMMAND_READ_FLASH 0x03u
#define AM32_COMMAND_SET_BUFFER 0xFEu
#define AM32_COMMAND_SET_ADDRESS 0xFFu
#define AM32_PROGRAM_CHUNK_SIZE 256u
#define AM32_MAX_REPLY_SIZE (AM32_PROGRAM_CHUNK_SIZE + 3u)
#define AM32_BOOTLOADER_ENTRY_MS 2300u
#define AM32_RESPONSE_TIMEOUT_US 50000u
// The AM32 bootloader's sendString() writes a reply back to back: one stop
// bit, then the next start bit. Read-flash data is read before sending, and
// DroneCAN builds mask their CAN interrupt meanwhile, so the next start edge
// is due half a bit after the stop-bit sample. 1 ms (about 19 bit times)
// leaves wide margin for a slow ESC, while a reply that stops mid-way
// releases interrupts quickly.
#define AM32_INTER_BYTE_TIMEOUT_US 1000u
// While the ESC erases and writes flash, the first reply byte can take up to
// AM32_RESPONSE_TIMEOUT_US. The flasher polls in masked slices this long and
// lets pending interrupts run between them; two bit times keep USB and timer
// latency low without opening the wait more than needed.
#define AM32_START_POLL_SLICE_US 100u
// SET_BUFFER replies started 275-423 us after release on the F421 bench.
// Cover the turnaround before servicing interrupts queued during transmission.
#define AM32_ACK_FIRST_SLICE_US 1000u
// After a failed reply the ESC may still be sending the rest of it, so the
// next command waits for the line to stay high this long. Inside a reply the
// flasher accepts, the longest high stretch is nine high bits (0xFF and its
// stop bit, 468 us) after a gap under AM32_INTER_BYTE_TIMEOUT_US, about
// 1.5 ms. Four byte times (2.08 ms) therefore always contain a low bit of a
// reply still in progress, and cost little on a retry.
#define AM32_IDLE_LINE_US (4u * AM32_BYTE_TIME_US)
#define AM32_CONNECT_ATTEMPTS 30u
#define AM32_PROGRAM_ATTEMPTS 3u
#define AM32_DEVICE_INFO_SIZE 9u
#define AM32_BOOTLOADER_PROTOCOL_MIN 1u
#define AM32_EXPECTED_PIN_CODE 0x14u
#define AM32_EXPECTED_FLASH_SIZE 0x1Fu
// Every AM32 image ends with its board name, padded with zeros. It is the only
// thing that tells apart boards with the same chip but other pins or dead time.
#define AM32_BOARD_NAME_SIZE 32u
#define AM32_APPLICATION_OFFSET 0x1000u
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

// Outcome of one bootloader reply, kept so a failed write can be explained.
typedef enum {
    AM32_REPLY_OK,
    AM32_REPLY_NO_START, // no start bit before the timeout
    AM32_REPLY_FRAMING,  // start bit not held or stop bit low
    AM32_REPLY_TOO_SLOW, // reply outlasted its whole-reply deadline
    AM32_REPLY_NOT_ACK,  // a whole byte arrived, but it was not ACK
    AM32_REPLY_BAD_CRC,  // read-back CRC did not match its data
    AM32_REPLY_MISMATCH, // read-back data differs from the image
} am32_reply_result_t;

typedef struct {
    am32_reply_result_t result;
    uint8_t byte;   // received byte for AM32_REPLY_NOT_ACK
    uint16_t index; // reply byte index for multi-byte replies
} am32_reply_t;

static const uint motor_pins[NUM_MOTORS] = {
    MOTOR0_PIN_BASE, MOTOR0_PIN_BASE + 1, MOTOR0_PIN_BASE + 2, MOTOR0_PIN_BASE + 3,
    MOTOR1_PIN_BASE, MOTOR1_PIN_BASE + 1, MOTOR1_PIN_BASE + 2, MOTOR1_PIN_BASE + 3,
};

static uint16_t crc16(const uint8_t *data, size_t length) {
    uint16_t crc = 0;
    for (size_t i = 0; i < length; ++i) {
        uint8_t value = data[i];
        for (uint8_t bit = 0; bit < 8; ++bit) {
            if (((value & 1u) ^ (crc & 1u)) != 0) {
                crc = (crc >> 1) ^ 0xA001u;
            } else {
                crc >>= 1;
            }
            value >>= 1;
        }
    }
    return crc;
}

static void append_crc(uint8_t *packet, size_t payload_length) {
    uint16_t crc = crc16(packet, payload_length);
    packet[payload_length] = (uint8_t)crc;
    packet[payload_length + 1] = (uint8_t)(crc >> 8);
}

static void set_receive(uint pin) {
    gpio_set_dir(pin, GPIO_IN);
    gpio_pull_up(pin);
}

// Bit timing runs from RAM against absolute deadlines. Each edge and sample
// point is placed relative to one reference timestamp, so loop overhead and
// flash (XIP) stalls cannot accumulate from bit to bit. Chained relative waits
// made the 19200-baud frame length depend on compiler output and code layout.
// Functions called from flash are no-inline so they cannot be copied there.
static void __not_in_flash_func(wait_until)(uint32_t deadline) {
    while ((int32_t)(time_us_32() - deadline) < 0) {
    }
}

// Returns when the line was released, when it was last known to be idle.
static uint32_t __no_inline_not_in_flash_func(send_masked)(uint pin, const uint8_t *data,
                                                           size_t length) {
    gpio_put(pin, true);
    gpio_set_dir(pin, GPIO_OUT);

    uint32_t edge = time_us_32();
    for (size_t i = 0; i < length; ++i) {
        uint8_t value = data[i];
        gpio_put(pin, false);
        edge += AM32_BIT_TIME_US;
        wait_until(edge);
        for (uint8_t bit = 0; bit < 8; ++bit) {
            gpio_put(pin, (value & 1u) != 0);
            value >>= 1;
            edge += AM32_BIT_TIME_US;
            wait_until(edge);
        }
        gpio_put(pin, true);
        edge += AM32_BIT_TIME_US;
        wait_until(edge);
    }
    // Release the wire before an interrupt can delay it: the ESC may start
    // its reply right after the last stop bit and must not meet a driven line.
    set_receive(pin);
    return time_us_32();
}

static void send_bytes(uint pin, const uint8_t *data, size_t length) {
    uint32_t interrupt_state = save_and_disable_interrupts();
    (void)send_masked(pin, data, length);
    restore_interrupts(interrupt_state);
}

// Waits, with interrupts masked, for the line to fall and estimates when it
// fell. high_at is the last time the line was seen high; it is updated while
// polling. The edge lies between the last high and the first low reading, so
// the midpoint is within half the gap between those readings. Back-to-back
// polls make that about the 1 us timer resolution. If an interrupt ran between two
// readings, the edge estimate is off by at most half of that interrupt, which
// keeps every sample point inside its bit for interrupts up to about one bit
// time (52 us). Pending interrupts may only run between slices when
// first_slice_us is nonzero.
static bool __not_in_flash_func(wait_for_start)(uint pin, uint32_t *interrupt_state,
                                                uint32_t *high_at, uint32_t timeout_us,
                                                uint32_t first_slice_us, uint32_t *edge) {
    uint32_t start = time_us_32();
    uint32_t slice_end = start + first_slice_us;
    for (;;) {
        uint32_t now = time_us_32();
        if (!gpio_get(pin)) {
            *edge = *high_at + (now - *high_at) / 2u;
            return true;
        }
        *high_at = now;
        if (now - start >= timeout_us) {
            return false;
        }
        if (first_slice_us != 0 && (int32_t)(now - slice_end) >= 0) {
            restore_interrupts(*interrupt_state);
            *interrupt_state = save_and_disable_interrupts();
            slice_end = now + AM32_START_POLL_SLICE_US;
        }
    }
}

// Every sample point is a mid-bit offset from the start edge. Returns with
// *high_at set to the stop-bit sample, the last time the line was seen high.
static am32_reply_result_t __not_in_flash_func(receive_byte)(uint pin, uint8_t *value,
                                                             uint32_t edge, uint32_t *high_at) {
    uint32_t sample = edge + AM32_HALF_BIT_TIME_US;
    wait_until(sample);
    if (gpio_get(pin)) {
        return AM32_REPLY_FRAMING;
    }

    uint8_t received = 0;
    for (uint8_t bit = 0; bit < 8; ++bit) {
        sample += AM32_BIT_TIME_US;
        wait_until(sample);
        if (gpio_get(pin)) {
            received |= (uint8_t)(1u << bit);
        }
    }
    sample += AM32_BIT_TIME_US;
    wait_until(sample);
    if (!gpio_get(pin)) {
        return AM32_REPLY_FRAMING;
    }
    *high_at = sample;
    *value = received;
    return AM32_REPLY_OK;
}

// Time from a reply's first start edge to the end of its last stop bit that
// the flasher accepts. Each byte is decoded from its own start edge, so a
// byte only decodes if the ESC's bit time is within about 5% of ours (the
// stop-bit sample, 9.5 bits after the edge, must stay inside its bit). A
// reply that decodes is therefore at most about 5% longer than nominal; one
// sixteenth (6.25%) covers that, and one inter-byte timeout allows a single
// stall the per-byte timeout already accepts. A 259-byte read-back gets
// 144 ms against its nominal 135 ms.
static uint32_t reply_budget_us(uint32_t length) {
    uint32_t expected = length * AM32_BYTE_TIME_US;
    return expected + (expected / 16u) + AM32_INTER_BYTE_TIMEOUT_US;
}

// Waits, with interrupts enabled, until the line has been high for
// AM32_IDLE_LINE_US, or for as long as the longest reply can last. An
// interrupt that hides every low bit of the window only lets a retry start
// early, and that retry fails and is logged like any other.
static void wait_for_idle_line(uint pin) {
    uint32_t start = time_us_32();
    uint32_t high_since = start;
    for (;;) {
        uint32_t now = time_us_32();
        if (!gpio_get(pin)) {
            high_since = now;
        } else if (now - high_since >= AM32_IDLE_LINE_US) {
            return;
        }
        if (now - start >= reply_budget_us(AM32_MAX_REPLY_SIZE) + AM32_IDLE_LINE_US) {
            return;
        }
    }
}

// Keep transmit and reply turnaround in one critical section. After a
// 134 ms payload, servicing pending interrupts at line release can hide the
// ACK start bit. Allow up to 1 ms for an ACK to start before yielding, then
// poll in short slices during longer waits (e.g. a flash erase). Once a reply
// starts, keep its bytes together until completion or the reply deadline.
// A read-back takes about 135 ms, bounded by reply_budget_us().
static am32_reply_t __no_inline_not_in_flash_func(exchange_bytes)(uint pin, const uint8_t *request,
                                                                  size_t request_length,
                                                                  uint8_t *data, uint16_t length) {
    uint32_t interrupt_state = save_and_disable_interrupts();
    uint32_t high_at = send_masked(pin, request, request_length);
    uint32_t first_slice = length == 1 ? AM32_ACK_FIRST_SLICE_US : AM32_START_POLL_SLICE_US;
    uint32_t latest_start = 0;
    am32_reply_t reply = {AM32_REPLY_OK, 0, 0};
    for (uint16_t i = 0; i < length; ++i) {
        bool first = i == 0;
        uint32_t timeout = first ? AM32_RESPONSE_TIMEOUT_US : AM32_INTER_BYTE_TIMEOUT_US;
        am32_reply_result_t result = AM32_REPLY_NO_START;
        if (!first) {
            int32_t left = (int32_t)(latest_start - time_us_32());
            if (left < (int32_t)timeout) {
                timeout = left > 0 ? (uint32_t)left : 0u;
                result = AM32_REPLY_TOO_SLOW;
            }
        }
        uint32_t edge = 0;
        if (wait_for_start(pin, &interrupt_state, &high_at, timeout, first ? first_slice : 0u,
                           &edge)) {
            if (first) {
                latest_start = edge + reply_budget_us(length) - AM32_BYTE_TIME_US;
            }
            result = receive_byte(pin, &data[i], edge, &high_at);
        }
        if (result != AM32_REPLY_OK) {
            reply = (am32_reply_t){result, 0, i};
            break;
        }
    }
    restore_interrupts(interrupt_state);
    if (reply.result == AM32_REPLY_OK) {
        // The last stop bit ends half a bit after its sample; the other half
        // bit covers the error in the start-edge estimate.
        wait_until(high_at + AM32_BIT_TIME_US);
    } else {
        wait_for_idle_line(pin);
    }
    return reply;
}

static am32_reply_t send_for_ack(uint pin, const uint8_t *packet, size_t length) {
    uint8_t response = 0;
    am32_reply_t reply = exchange_bytes(pin, packet, length, &response, 1);
    if (reply.result == AM32_REPLY_OK && response != AM32_ACK) {
        reply = (am32_reply_t){AM32_REPLY_NOT_ACK, response, 0};
    }
    return reply;
}

static am32_reply_t set_address(uint pin, uint16_t address) {
    uint8_t packet[6] = {
        AM32_COMMAND_SET_ADDRESS, 0, (uint8_t)(address >> 8), (uint8_t)address, 0, 0,
    };
    append_crc(packet, 4);
    return send_for_ack(pin, packet, sizeof(packet));
}

static am32_reply_t set_buffer(uint pin, const uint8_t *data, uint16_t length) {
    uint8_t command[6] = {
        AM32_COMMAND_SET_BUFFER, 0, length == AM32_PROGRAM_CHUNK_SIZE ? 1u : 0u,
        (uint8_t)length,         0, 0,
    };
    append_crc(command, 4);
    send_bytes(pin, command, sizeof(command));

    // SET_BUFFER has no acknowledgement. The bootloader recognizes the end
    // of this command from the inter-packet gap before accepting the payload.
    busy_wait_us_32(500);

    uint8_t payload[AM32_PROGRAM_CHUNK_SIZE + 2];
    memcpy(payload, data, length);
    append_crc(payload, length);
    am32_reply_t reply = {AM32_REPLY_NO_START, 0, 0};
    for (uint8_t attempt = 0; attempt < AM32_PROGRAM_ATTEMPTS; ++attempt) {
        reply = send_for_ack(pin, payload, (size_t)length + 2);
        // After a damaged payload the bootloader takes no command, not even a
        // handshake, until the payload arrives intact. After any other reply it
        // may be waiting for a command, which a payload must not be mistaken for.
        if (reply.result != AM32_REPLY_NOT_ACK || reply.byte != AM32_BAD_CRC) {
            break;
        }
    }
    return reply;
}

static am32_reply_t program_buffer(uint pin) {
    uint8_t packet[4] = {AM32_COMMAND_PROGRAM_FLASH, 0, 0, 0};
    append_crc(packet, 2);
    return send_for_ack(pin, packet, sizeof(packet));
}

// Reads length bytes from the address that was set before.
static am32_reply_t read_flash(uint pin, uint8_t *data, uint16_t length) {
    uint8_t command[4] = {AM32_COMMAND_READ_FLASH, (uint8_t)length, 0, 0};
    append_crc(command, 2);

    uint8_t response[AM32_PROGRAM_CHUNK_SIZE + 3];
    am32_reply_t reply =
        exchange_bytes(pin, command, sizeof(command), response, (uint16_t)(length + 3));
    if (reply.result != AM32_REPLY_OK) {
        return reply;
    }
    uint16_t received_crc = (uint16_t)response[length] | ((uint16_t)response[length + 1] << 8);
    if (received_crc != crc16(response, length)) {
        return (am32_reply_t){AM32_REPLY_BAD_CRC, 0, length};
    }
    if (response[length + 2] != AM32_ACK) {
        return (am32_reply_t){AM32_REPLY_NOT_ACK, response[length + 2], (uint16_t)(length + 2)};
    }
    memcpy(data, response, length);
    return reply;
}

// Reads the chunk back after its address is set and compares it with data.
static am32_reply_t verify_flash(uint pin, const uint8_t *data, uint16_t length, bool settings) {
    uint8_t stored[AM32_PROGRAM_CHUNK_SIZE];
    am32_reply_t reply = read_flash(pin, stored, length);
    if (reply.result != AM32_REPLY_OK) {
        return reply;
    }
    for (uint16_t i = 0; i < length; ++i) {
        if (stored[i] != data[i] && !(settings && i == AM32_SETTINGS_BOOTLOADER_VERSION)) {
            return (am32_reply_t){AM32_REPLY_MISMATCH, stored[i], i};
        }
    }
    return reply;
}

static bool connect_motor(uint pin, uint8_t *device_info) {
    uint8_t handshake[17] = {0};
    handshake[8] = 13;
    handshake[9] = 66;
    handshake[16] = 0x7D;
    return exchange_bytes(pin, handshake, sizeof(handshake), device_info, AM32_DEVICE_INFO_SIZE)
               .result == AM32_REPLY_OK;
}

static bool target_matches(const uint8_t *device_info) {
    return device_info[0] == '4' && device_info[1] == '7' && device_info[2] == '1' &&
           device_info[3] == AM32_EXPECTED_PIN_CODE && device_info[4] == AM32_EXPECTED_FLASH_SIZE &&
           device_info[7] >= AM32_BOOTLOADER_PROTOCOL_MIN && device_info[8] == AM32_ACK;
}

void am32_bootloader_run_all(uint8_t except_motor) {
    const uint8_t run_command[4] = {AM32_COMMAND_RUN, 0, 0, 0};
    for (uint8_t motor = 0; motor < NUM_MOTORS; ++motor) {
        if (motor != except_motor) {
            send_bytes(motor_pins[motor], run_command, sizeof(run_command));
        }
        gpio_disable_pulls(motor_pins[motor]);
    }
}

static bool wait_for_motor(uint8_t motor, esc_firmware_update_error_t *error) {
    uint8_t device_info[AM32_DEVICE_INFO_SIZE];
    for (uint8_t attempt = 0; attempt < AM32_CONNECT_ATTEMPTS; ++attempt) {
        if (connect_motor(motor_pins[motor], device_info)) {
            if (!target_matches(device_info)) {
                log_warnf("ESC %u bootloader is not the supported target; device info "
                          "%02X %02X %02X %02X %02X %02X %02X %02X %02X",
                          motor + 1u, device_info[0], device_info[1], device_info[2],
                          device_info[3], device_info[4], device_info[5], device_info[6],
                          device_info[7], device_info[8]);
                *error = ESC_FIRMWARE_UPDATE_ERROR_WRONG_TARGET;
                return false;
            }
            return true;
        }
        sleep_ms(70);
    }
    *error = ESC_FIRMWARE_UPDATE_ERROR_BOOTLOADER_CONNECT;
    return false;
}

static bool read_range(uint8_t motor, uint16_t address, uint8_t *data, uint16_t length) {
    uint pin = motor_pins[motor];
    for (uint8_t attempt = 0; attempt < AM32_PROGRAM_ATTEMPTS; ++attempt) {
        if (set_address(pin, address).result == AM32_REPLY_OK &&
            read_flash(pin, data, length).result == AM32_REPLY_OK) {
            return true;
        }
    }
    return false;
}

// Compares names up to and including the terminating zero.
static bool board_name_matches(const uint8_t *stored, const uint8_t *wanted) {
    for (uint8_t i = 0; i < AM32_BOARD_NAME_SIZE; ++i) {
        if (stored[i] != wanted[i]) {
            return false;
        }
        if (wanted[i] == 0) {
            break;
        }
    }
    return true;
}

// The name is the last part of the lock to be written, so it proves that the
// settings before it are complete.
static bool locked_for_board(const uint8_t *settings, const uint8_t *wanted) {
    return settings[AM32_SETTINGS_START] == AM32_START_LOCKED &&
           board_name_matches(&settings[AM32_SETTINGS_LOCK_NAME], wanted);
}

static void log_wrong_board(uint8_t motor, const uint8_t *stored) {
    char name[AM32_BOARD_NAME_SIZE + 1u] = {0};
    for (uint8_t i = 0; i < AM32_BOARD_NAME_SIZE && stored[i] != 0; ++i) {
        name[i] = stored[i] >= ' ' && stored[i] <= '~' ? (char)stored[i] : '?';
    }
    log_warnf("ESC %u is another board than the firmware is for: \"%s\"", motor + 1u, name);
}

// Confirms that the ESC is the board the image was built for, from the installed
// firmware or from the lock of an interrupted flash. Returns its settings page.
static bool confirm_board(uint8_t motor, const uint8_t *image, uint16_t image_size,
                          uint8_t *settings, esc_firmware_update_error_t *error) {
    const uint16_t name_offset = image_size - AM32_BOARD_NAME_SIZE;
    const uint8_t *wanted = &image[name_offset];
    uint8_t stored[AM32_BOARD_NAME_SIZE];
    *error = ESC_FIRMWARE_UPDATE_ERROR_WRONG_BOARD;
    if (!read_range(motor, (uint16_t)(AM32_APPLICATION_OFFSET + name_offset), stored,
                    sizeof(stored)) ||
        !read_range(motor, (uint16_t)(AM32_APPLICATION_OFFSET + image_size), settings,
                    AM32_SETTINGS_SIZE)) {
        log_warnf("ESC %u did not report its board name", motor + 1u);
        return false;
    }
    if (board_name_matches(stored, wanted) || locked_for_board(settings, wanted)) {
        return true;
    }
    log_wrong_board(motor, stored);
    return false;
}

// One line per failed attempt, logged after the bit timing has finished.
static void log_write_failure(uint8_t motor, uint16_t offset, uint8_t attempt, const char *step,
                              am32_reply_t reply) {
    unsigned esc = motor + 1u;
    unsigned number = attempt + 1u;
    unsigned at = offset;
    unsigned index = reply.index;
    switch (reply.result) {
    case AM32_REPLY_NO_START:
        log_warnf("ESC %u offset %u attempt %u/%u: %s got no reply (no start bit) at byte %u", esc,
                  at, number, AM32_PROGRAM_ATTEMPTS, step, index);
        break;
    case AM32_REPLY_FRAMING:
        log_warnf("ESC %u offset %u attempt %u/%u: %s framing error (start/stop bit) at byte %u",
                  esc, at, number, AM32_PROGRAM_ATTEMPTS, step, index);
        break;
    case AM32_REPLY_TOO_SLOW:
        log_warnf("ESC %u offset %u attempt %u/%u: %s reply too slow (deadline) at byte %u", esc,
                  at, number, AM32_PROGRAM_ATTEMPTS, step, index);
        break;
    case AM32_REPLY_NOT_ACK:
        log_warnf("ESC %u offset %u attempt %u/%u: %s replied 0x%02X, not ACK 0x30", esc, at,
                  number, AM32_PROGRAM_ATTEMPTS, step, reply.byte);
        break;
    case AM32_REPLY_BAD_CRC:
        log_warnf("ESC %u offset %u attempt %u/%u: %s read-back CRC mismatch", esc, at, number,
                  AM32_PROGRAM_ATTEMPTS, step);
        break;
    case AM32_REPLY_MISMATCH:
        log_warnf("ESC %u offset %u attempt %u/%u: %s read-back differs at byte %u (0x%02X)", esc,
                  at, number, AM32_PROGRAM_ATTEMPTS, step, index, reply.byte);
        break;
    case AM32_REPLY_OK:
        break;
    }
}

static bool program_chunk(uint8_t motor, const uint8_t *data, uint16_t offset, uint16_t length,
                          bool settings, esc_firmware_update_error_t *error) {
    uint pin = motor_pins[motor];
    uint16_t address = (uint16_t)(AM32_APPLICATION_OFFSET + offset);

    for (uint8_t attempt = 0; attempt < AM32_PROGRAM_ATTEMPTS; ++attempt) {
        const char *step = "set_address";
        am32_reply_t reply = set_address(pin, address);
        if (reply.result == AM32_REPLY_OK) {
            step = "set_buffer";
            reply = set_buffer(pin, data, length);
        }
        if (reply.result == AM32_REPLY_OK) {
            step = "program";
            reply = program_buffer(pin);
        }
        bool verifying = reply.result == AM32_REPLY_OK;
        if (verifying) {
            step = "verify set_address";
            reply = set_address(pin, address);
        }
        if (reply.result == AM32_REPLY_OK) {
            step = "verify";
            reply = verify_flash(pin, data, length, settings);
        }
        if (reply.result == AM32_REPLY_OK) {
            return true;
        }
        *error = verifying ? ESC_FIRMWARE_UPDATE_ERROR_VERIFY : ESC_FIRMWARE_UPDATE_ERROR_PROGRAM;
        log_write_failure(motor, offset, attempt, step, reply);
    }
    return false;
}

// Settings are written in ascending order, so a power cut leaves the rest erased.
static bool settings_complete(const uint8_t *settings) {
    return settings[AM32_SETTINGS_START] == AM32_START_ALLOWED &&
           settings[AM32_SETTINGS_AUTO_ADVANCE] != 0xFFu;
}

// Stops the bootloader from starting the application, and leaves the settings to
// restore afterwards in settings.
static bool lock_motor(uint8_t motor, const uint8_t *image, uint16_t image_size, uint8_t *settings,
                       esc_firmware_update_error_t *error, bool *modified) {
    const uint8_t *name = &image[image_size - AM32_BOARD_NAME_SIZE];
    if (locked_for_board(settings, name)) {
        // Interrupted earlier. Writing the lock again could lose its name.
        return true;
    }
    if (!settings_complete(settings)) {
        // Version 0 makes the application load its defaults.
        memset(settings, 0xFF, AM32_SETTINGS_SIZE);
        settings[AM32_SETTINGS_VERSION] = 0;
    }
    settings[AM32_SETTINGS_START] = AM32_START_LOCKED;
    memcpy(&settings[AM32_SETTINGS_LOCK_NAME], name, AM32_BOARD_NAME_SIZE);
    // A failed program command may still have changed flash. Mark the bank unsafe
    // before issuing the first write, not after its ACK.
    *modified = true;
    return program_chunk(motor, settings, image_size, AM32_SETTINGS_SIZE, true, error);
}

static bool unlock_motor(uint8_t motor, uint16_t image_size, uint8_t *settings,
                         esc_firmware_update_error_t *error) {
    settings[AM32_SETTINGS_START] = AM32_START_ALLOWED;
    memset(&settings[AM32_SETTINGS_LOCK_NAME], 0xFF, AM32_BOARD_NAME_SIZE);
    return program_chunk(motor, settings, image_size, AM32_SETTINGS_SIZE, true, error);
}

static bool flash_motor(uint8_t motor, const uint8_t *image, uint16_t image_size,
                        esc_firmware_update_error_t *error, bool *modified) {
    uint8_t settings[AM32_SETTINGS_SIZE];
    // The bank was checked before, but flashing the other ESCs takes minutes in
    // which this one can have been replaced.
    if (!confirm_board(motor, image, image_size, settings, error) ||
        !lock_motor(motor, image, image_size, settings, error, modified)) {
        return false;
    }
    *modified = true;
    for (uint16_t offset = 0; offset < image_size; offset += AM32_PROGRAM_CHUNK_SIZE) {
        uint16_t remaining = image_size - offset;
        uint16_t length = remaining < AM32_PROGRAM_CHUNK_SIZE ? remaining : AM32_PROGRAM_CHUNK_SIZE;
        if (!program_chunk(motor, &image[offset], offset, length, false, error)) {
            return false;
        }
        esc_firmware_update_send_status(ESC_FIRMWARE_UPDATE_STATUS_MOTOR_BEGIN, motor,
                                        ESC_FIRMWARE_UPDATE_ERROR_NONE, (uint32_t)offset + length);
    }
    return unlock_motor(motor, image_size, settings, error);
}

bool am32_bootloader_flash_all(const uint8_t *image, uint16_t image_size,
                               esc_firmware_update_error_t *error, uint8_t *failed_motor,
                               bool *modified) {
    *modified = false;
    for (uint8_t motor = 0; motor < NUM_MOTORS; ++motor) {
        gpio_init(motor_pins[motor]);
        gpio_put(motor_pins[motor], true);
        gpio_set_dir(motor_pins[motor], GPIO_OUT);
    }

    esc_firmware_update_send_status(ESC_FIRMWARE_UPDATE_STATUS_ENTERING_BOOTLOADER, UINT8_MAX,
                                    ESC_FIRMWARE_UPDATE_ERROR_NONE, 0);
    // The application resets after two seconds without DShot. Its bootloader
    // then waits indefinitely while the UART line remains idle high, so all
    // eight bootloaders can be entered together before programming begins.
    sleep_ms(AM32_BOOTLOADER_ENTRY_MS);

    // Prove that every ESC that answers is the board this image is for before
    // writing the first byte. A wrong target therefore remains a fully
    // recoverable pre-write failure for the entire bank. A slot whose
    // bootloader never answers has no ESC to flash, so it is reported and
    // skipped; each report also keeps the host's status timeout alive.
    uint8_t present = 0;
    for (uint8_t motor = 0; motor < NUM_MOTORS; ++motor) {
        *failed_motor = motor;
        if (wait_for_motor(motor, error)) {
            uint8_t settings[AM32_SETTINGS_SIZE];
            if (!confirm_board(motor, image, image_size, settings, error)) {
                return false;
            }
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
        if (!flash_motor(motor, image, image_size, error, modified)) {
            return false;
        }
        esc_firmware_update_send_status(ESC_FIRMWARE_UPDATE_STATUS_MOTOR_DONE, motor,
                                        ESC_FIRMWARE_UPDATE_ERROR_NONE, image_size);
    }

    am32_bootloader_run_all(UINT8_MAX);
    *error = ESC_FIRMWARE_UPDATE_ERROR_NONE;
    *failed_motor = UINT8_MAX;
    return true;
}
