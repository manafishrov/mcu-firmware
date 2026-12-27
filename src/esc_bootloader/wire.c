#include "wire.h"
#include "esc_firmware/update.h"
#include "log.h"
#include "motors.h"
#include <hardware/gpio.h>
#include <hardware/sync.h>
#include <hardware/timer.h>
#include <pico/platform.h>
#include <pico/platform/sections.h>
#include <pico/types.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define WIRE_BIT_TIME_US 52u
#define WIRE_HALF_BIT_TIME_US 26u
#define WIRE_BYTE_TIME_US (10u * WIRE_BIT_TIME_US)
// The BLHeli bootloader waits two bit times before each byte of a reply.
#define WIRE_REPLY_BYTE_TIME_US (12u * WIRE_BIT_TIME_US)
#define WIRE_BAD_CRC 0xC2u
#define WIRE_COMMAND_RUN 0x00u
#define WIRE_COMMAND_PROGRAM_FLASH 0x01u
#define WIRE_COMMAND_ERASE_FLASH 0x02u
#define WIRE_COMMAND_READ_FLASH 0x03u
#define WIRE_COMMAND_SET_BUFFER 0xFEu
#define WIRE_COMMAND_SET_ADDRESS 0xFFu
#define WIRE_MAX_REPLY_SIZE (WIRE_CHUNK_SIZE + 3u)
#define WIRE_RESPONSE_TIMEOUT_US 50000u
// Some of the supported chips need several times longer to erase a page.
#define WIRE_FLASH_TIMEOUT_US 500000u
// The AM32 bootloader's sendString() writes a reply back to back: one stop
// bit, then the next start bit. Read-flash data is read before sending, and
// DroneCAN builds mask their CAN interrupt meanwhile, so the next start edge
// is due half a bit after the stop-bit sample. 1 ms (about 19 bit times)
// leaves wide margin for a slow ESC, while a reply that stops mid-way
// releases interrupts quickly.
#define WIRE_INTER_BYTE_TIMEOUT_US 1000u
// While the ESC erases and writes flash, the first reply byte can take up to
// WIRE_RESPONSE_TIMEOUT_US. The flasher polls in masked slices this long and
// lets pending interrupts run between them; two bit times keep USB and timer
// latency low without opening the wait more than needed.
#define WIRE_START_POLL_SLICE_US 100u
// SET_BUFFER replies started 275-423 us after release on the F421 bench.
// Cover the turnaround before servicing interrupts queued during transmission.
#define WIRE_ACK_FIRST_SLICE_US 1000u
// After a failed reply the ESC may still be sending the rest of it, so the
// next command waits for the line to stay high this long. Inside a reply the
// flasher accepts, the longest high stretch is nine high bits (0xFF and its
// stop bit, 468 us) after a gap under WIRE_INTER_BYTE_TIMEOUT_US, about
// 1.5 ms. Four byte times (2.08 ms) therefore always contain a low bit of a
// reply still in progress, and cost little on a retry.
#define WIRE_IDLE_LINE_US (4u * WIRE_BYTE_TIME_US)
// Outcome of one bootloader reply, kept so a failed write can be explained.
typedef enum {
    WIRE_REPLY_OK,
    WIRE_REPLY_NO_START, // no start bit before the timeout
    WIRE_REPLY_FRAMING,  // start bit not held or stop bit low
    WIRE_REPLY_TOO_SLOW, // reply outlasted its whole-reply deadline
    WIRE_REPLY_NOT_ACK,  // a whole byte arrived, but it was not ACK
    WIRE_REPLY_BAD_CRC,  // read-back CRC did not match its data
    WIRE_REPLY_MISMATCH, // read-back data differs from the image
} wire_reply_result_t;

typedef struct {
    wire_reply_result_t result;
    uint8_t byte;   // received byte for WIRE_REPLY_NOT_ACK
    uint16_t index; // reply byte index for multi-byte replies
} wire_reply_t;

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
        edge += WIRE_BIT_TIME_US;
        wait_until(edge);
        for (uint8_t bit = 0; bit < 8; ++bit) {
            gpio_put(pin, (value & 1u) != 0);
            value >>= 1;
            edge += WIRE_BIT_TIME_US;
            wait_until(edge);
        }
        gpio_put(pin, true);
        edge += WIRE_BIT_TIME_US;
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
            slice_end = now + WIRE_START_POLL_SLICE_US;
        }
    }
}

// Every sample point is a mid-bit offset from the start edge. Returns with
// *high_at set to the stop-bit sample, the last time the line was seen high.
static wire_reply_result_t __not_in_flash_func(receive_byte)(uint pin, uint8_t *value,
                                                             uint32_t edge, uint32_t *high_at) {
    uint32_t sample = edge + WIRE_HALF_BIT_TIME_US;
    wait_until(sample);
    if (gpio_get(pin)) {
        return WIRE_REPLY_FRAMING;
    }

    uint8_t received = 0;
    for (uint8_t bit = 0; bit < 8; ++bit) {
        sample += WIRE_BIT_TIME_US;
        wait_until(sample);
        if (gpio_get(pin)) {
            received |= (uint8_t)(1u << bit);
        }
    }
    sample += WIRE_BIT_TIME_US;
    wait_until(sample);
    if (!gpio_get(pin)) {
        return WIRE_REPLY_FRAMING;
    }
    *high_at = sample;
    *value = received;
    return WIRE_REPLY_OK;
}

// Time from a reply's first start edge to the end of its last stop bit that
// the flasher accepts. Each byte is decoded from its own start edge, so a
// byte only decodes if the ESC's bit time is within about 5% of ours (the
// stop-bit sample, 9.5 bits after the edge, must stay inside its bit). A
// reply that decodes is therefore at most about 5% longer than nominal; one
// sixteenth (6.25%) covers that, and one inter-byte timeout allows a single
// stall the per-byte timeout already accepts. A 259-byte read-back gets
// 173 ms; it takes 135 ms from AM32 and 162 ms from BLHeli.
static uint32_t reply_budget_us(uint32_t length) {
    uint32_t expected = length * WIRE_REPLY_BYTE_TIME_US;
    return expected + (expected / 16u) + WIRE_INTER_BYTE_TIMEOUT_US;
}

// Waits, with interrupts enabled, until the line has been high for
// WIRE_IDLE_LINE_US, or for as long as the longest reply can last. An
// interrupt that hides every low bit of the window only lets a retry start
// early, and that retry fails and is logged like any other.
static void wait_for_idle_line(uint pin) {
    uint32_t start = time_us_32();
    uint32_t high_since = start;
    for (;;) {
        uint32_t now = time_us_32();
        if (!gpio_get(pin)) {
            high_since = now;
        } else if (now - high_since >= WIRE_IDLE_LINE_US) {
            return;
        }
        if (now - start >= reply_budget_us(WIRE_MAX_REPLY_SIZE) + WIRE_IDLE_LINE_US) {
            return;
        }
    }
}

// Keep transmit and reply turnaround in one critical section. After a
// 134 ms payload, servicing pending interrupts at line release can hide the
// ACK start bit. Allow up to 1 ms for an ACK to start before yielding, then
// poll in short slices during longer waits (e.g. a flash erase). Once a reply
// starts, keep its bytes together until completion or the reply deadline.
// A read-back takes up to 162 ms, bounded by reply_budget_us().
static wire_reply_t __no_inline_not_in_flash_func(exchange_bytes)(uint pin, const uint8_t *request,
                                                                  size_t request_length,
                                                                  uint8_t *data, uint16_t length,
                                                                  uint32_t start_timeout_us) {
    uint32_t interrupt_state = save_and_disable_interrupts();
    uint32_t high_at = send_masked(pin, request, request_length);
    uint32_t first_slice = length == 1 ? WIRE_ACK_FIRST_SLICE_US : WIRE_START_POLL_SLICE_US;
    uint32_t latest_start = 0;
    wire_reply_t reply = {WIRE_REPLY_OK, 0, 0};
    for (uint16_t i = 0; i < length; ++i) {
        bool first = i == 0;
        uint32_t timeout = first ? start_timeout_us : WIRE_INTER_BYTE_TIMEOUT_US;
        wire_reply_result_t result = WIRE_REPLY_NO_START;
        if (!first) {
            int32_t left = (int32_t)(latest_start - time_us_32());
            if (left < (int32_t)timeout) {
                timeout = left > 0 ? (uint32_t)left : 0u;
                result = WIRE_REPLY_TOO_SLOW;
            }
        }
        uint32_t edge = 0;
        if (wait_for_start(pin, &interrupt_state, &high_at, timeout, first ? first_slice : 0u,
                           &edge)) {
            if (first) {
                latest_start = edge + reply_budget_us(length) - WIRE_BYTE_TIME_US;
            }
            result = receive_byte(pin, &data[i], edge, &high_at);
        }
        if (result != WIRE_REPLY_OK) {
            reply = (wire_reply_t){result, 0, i};
            break;
        }
    }
    restore_interrupts(interrupt_state);
    if (reply.result == WIRE_REPLY_OK) {
        // The last stop bit ends half a bit after its sample; the other half
        // bit covers the error in the start-edge estimate.
        wait_until(high_at + WIRE_BIT_TIME_US);
    } else {
        wait_for_idle_line(pin);
    }
    return reply;
}

static wire_reply_t send_for_ack(uint pin, const uint8_t *packet, size_t length,
                                 uint32_t timeout_us) {
    uint8_t response = 0;
    wire_reply_t reply = exchange_bytes(pin, packet, length, &response, 1, timeout_us);
    if (reply.result == WIRE_REPLY_OK && response != WIRE_ACK) {
        reply = (wire_reply_t){WIRE_REPLY_NOT_ACK, response, 0};
    }
    return reply;
}

static wire_reply_t set_address(uint pin, uint16_t address) {
    uint8_t packet[6] = {
        WIRE_COMMAND_SET_ADDRESS, 0, (uint8_t)(address >> 8), (uint8_t)address, 0, 0,
    };
    append_crc(packet, 4);
    return send_for_ack(pin, packet, sizeof(packet), WIRE_RESPONSE_TIMEOUT_US);
}

static wire_reply_t set_buffer(uint pin, const uint8_t *data, uint16_t length, bool resend) {
    uint8_t command[6] = {
        WIRE_COMMAND_SET_BUFFER, 0, length == WIRE_CHUNK_SIZE ? 1u : 0u, (uint8_t)length, 0, 0,
    };
    append_crc(command, 4);
    send_bytes(pin, command, sizeof(command));

    // SET_BUFFER has no acknowledgement. The bootloader recognizes the end
    // of this command from the inter-packet gap before accepting the payload.
    busy_wait_us_32(500);

    uint8_t payload[WIRE_CHUNK_SIZE + 2];
    memcpy(payload, data, length);
    append_crc(payload, length);
    wire_reply_t reply = {WIRE_REPLY_NO_START, 0, 0};
    for (uint8_t attempt = 0; attempt < WIRE_PROGRAM_ATTEMPTS; ++attempt) {
        reply = send_for_ack(pin, payload, (size_t)length + 2, WIRE_RESPONSE_TIMEOUT_US);
        // After a damaged payload the AM32 bootloader takes no command, not even a
        // handshake, until the payload arrives intact. After any other reply it
        // may be waiting for a command, which a payload must not be mistaken for.
        if (!resend || reply.result != WIRE_REPLY_NOT_ACK || reply.byte != WIRE_BAD_CRC) {
            break;
        }
    }
    return reply;
}

static wire_reply_t change_flash(uint pin, uint8_t operation) {
    uint8_t packet[4] = {operation, 0, 0, 0};
    append_crc(packet, 2);
    return send_for_ack(pin, packet, sizeof(packet), WIRE_FLASH_TIMEOUT_US);
}

// Reads length bytes from the address that was set before.
static wire_reply_t read_flash(uint pin, uint8_t *data, uint16_t length) {
    uint8_t command[4] = {WIRE_COMMAND_READ_FLASH, (uint8_t)length, 0, 0};
    append_crc(command, 2);

    uint8_t response[WIRE_CHUNK_SIZE + 3];
    wire_reply_t reply = exchange_bytes(pin, command, sizeof(command), response,
                                        (uint16_t)(length + 3), WIRE_RESPONSE_TIMEOUT_US);
    if (reply.result != WIRE_REPLY_OK) {
        return reply;
    }
    uint16_t received_crc = (uint16_t)response[length] | ((uint16_t)response[length + 1] << 8);
    if (received_crc != crc16(response, length)) {
        return (wire_reply_t){WIRE_REPLY_BAD_CRC, 0, length};
    }
    if (response[length + 2] != WIRE_ACK) {
        return (wire_reply_t){WIRE_REPLY_NOT_ACK, response[length + 2], (uint16_t)(length + 2)};
    }
    memcpy(data, response, length);
    return reply;
}

// Reads the chunk back after its address is set and compares it with what was written.
static wire_reply_t verify_flash(uint pin, const wire_write_t *write) {
    uint8_t stored[WIRE_CHUNK_SIZE];
    wire_reply_t reply = read_flash(pin, stored, write->length);
    if (reply.result != WIRE_REPLY_OK) {
        return reply;
    }
    for (uint16_t i = 0; i < write->length; ++i) {
        if (stored[i] != write->data[i] && i != write->ignored_index) {
            return (wire_reply_t){WIRE_REPLY_MISMATCH, stored[i], i};
        }
    }
    return reply;
}

void wire_idle_all(void) {
    for (uint8_t motor = 0; motor < NUM_MOTORS; ++motor) {
        gpio_init(motor_pins[motor]);
        gpio_put(motor_pins[motor], true);
        gpio_set_dir(motor_pins[motor], GPIO_OUT);
    }
}

bool wire_connect(uint8_t motor, uint8_t info[WIRE_DEVICE_INFO_SIZE]) {
    // The BLHeli bootloader looks for its name and checksum, and restarts on the
    // zeros if it was already connected. The AM32 bootloader checks the length and
    // bytes 8, 9 and 16.
    uint8_t hello[17] = {0, 0, 0, 0, 0, 0, 0, 0, 0x0D, 'B', 'L', 'H', 'e', 'l', 'i', 0xF4, 0x7D};
    return exchange_bytes(motor_pins[motor], hello, sizeof(hello), info, WIRE_DEVICE_INFO_SIZE,
                          WIRE_RESPONSE_TIMEOUT_US)
               .result == WIRE_REPLY_OK;
}

void wire_run(uint8_t motor, bool blheli) {
    uint8_t packet[4] = {WIRE_COMMAND_RUN, blheli ? 1u : 0u, 0, 0};
    append_crc(packet, 2);
    send_bytes(motor_pins[motor], packet, sizeof(packet));
    gpio_disable_pulls(motor_pins[motor]);
}

bool wire_read(uint8_t motor, uint16_t address, uint8_t *data, uint16_t length) {
    uint pin = motor_pins[motor];
    for (uint8_t attempt = 0; attempt < WIRE_PROGRAM_ATTEMPTS; ++attempt) {
        if (set_address(pin, address).result == WIRE_REPLY_OK &&
            read_flash(pin, data, length).result == WIRE_REPLY_OK) {
            return true;
        }
    }
    return false;
}

// One line per failed attempt, logged after the bit timing has finished.
static void log_write_failure(uint8_t motor, const wire_write_t *write, uint8_t attempt,
                              const char *step, wire_reply_t reply) {
    unsigned esc = motor + 1u;
    unsigned number = attempt + 1u;
    unsigned at = write->address;
    unsigned attempts = write->attempts;
    unsigned index = reply.index;
    switch (reply.result) {
    case WIRE_REPLY_NO_START:
        log_warnf("ESC %u address %04X attempt %u/%u: %s got no reply (no start bit) at byte %u",
                  esc, at, number, attempts, step, index);
        break;
    case WIRE_REPLY_FRAMING:
        log_warnf("ESC %u address %04X attempt %u/%u: %s framing error (start/stop bit) at byte %u",
                  esc, at, number, attempts, step, index);
        break;
    case WIRE_REPLY_TOO_SLOW:
        log_warnf("ESC %u address %04X attempt %u/%u: %s reply too slow (deadline) at byte %u", esc,
                  at, number, attempts, step, index);
        break;
    case WIRE_REPLY_NOT_ACK:
        log_warnf("ESC %u address %04X attempt %u/%u: %s replied 0x%02X, not ACK 0x30", esc, at,
                  number, attempts, step, reply.byte);
        break;
    case WIRE_REPLY_BAD_CRC:
        log_warnf("ESC %u address %04X attempt %u/%u: %s read-back CRC mismatch", esc, at, number,
                  attempts, step);
        break;
    case WIRE_REPLY_MISMATCH:
        log_warnf("ESC %u address %04X attempt %u/%u: %s read-back differs at byte %u (0x%02X)",
                  esc, at, number, attempts, step, index, reply.byte);
        break;
    case WIRE_REPLY_OK:
        break;
    }
}

bool wire_write(uint8_t motor, const wire_write_t *write, esc_firmware_update_error_t *error) {
    uint pin = motor_pins[motor];
    for (uint8_t attempt = 0; attempt < write->attempts; ++attempt) {
        const char *step = "set_address";
        wire_reply_t reply = set_address(pin, write->address);
        if (reply.result == WIRE_REPLY_OK) {
            step = "set_buffer";
            reply = set_buffer(pin, write->data, write->length, write->resend_payload);
        }
        // The payload is already in the ESC, so the page stays erased only briefly.
        if (reply.result == WIRE_REPLY_OK && write->erase) {
            step = "erase";
            reply = change_flash(pin, WIRE_COMMAND_ERASE_FLASH);
        }
        bool programmed = false;
        if (reply.result == WIRE_REPLY_OK && !write->leave_erased) {
            step = "program";
            reply = change_flash(pin, WIRE_COMMAND_PROGRAM_FLASH);
            // Without an answer the flash may still have been written. Read it before
            // writing again, which not every chip allows.
            programmed = reply.result != WIRE_REPLY_NOT_ACK;
        }
        bool verifying = programmed || reply.result == WIRE_REPLY_OK;
        if (verifying) {
            step = "verify set_address";
            reply = set_address(pin, write->address);
        }
        if (reply.result == WIRE_REPLY_OK) {
            step = "verify";
            reply = verify_flash(pin, write);
        }
        if (reply.result == WIRE_REPLY_OK) {
            return true;
        }
        *error = verifying ? ESC_FIRMWARE_UPDATE_ERROR_VERIFY : ESC_FIRMWARE_UPDATE_ERROR_PROGRAM;
        log_write_failure(motor, write, attempt, step, reply);
    }
    return false;
}
