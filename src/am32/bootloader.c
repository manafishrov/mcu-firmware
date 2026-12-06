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
static uint32_t __no_inline_not_in_flash_func(send_bytes)(uint pin, const uint8_t *data,
                                                          size_t length) {
    gpio_put(pin, true);
    gpio_set_dir(pin, GPIO_OUT);

    uint32_t interrupt_state = save_and_disable_interrupts();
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
    uint32_t released = time_us_32();
    restore_interrupts(interrupt_state);
    return released;
}

// Waits, with interrupts masked, for the line to fall and estimates when it
// fell. high_at is the last time the line was seen high; it is updated while
// polling. The edge lies between the last high and the first low reading, so
// the midpoint is within half the gap between those readings. Back-to-back
// polls make that about the 1 us timer resolution. If an interrupt ran between two
// readings, the edge estimate is off by at most half of that interrupt, which
// keeps every sample point inside its bit for interrupts up to about one bit
// time (52 us). Pending interrupts may only run between slices when
// sliced is set.
static bool __not_in_flash_func(wait_for_start)(uint pin, uint32_t *interrupt_state,
                                                uint32_t *high_at, uint32_t timeout_us, bool sliced,
                                                uint32_t *edge) {
    uint32_t start = time_us_32();
    uint32_t slice_end = start + AM32_START_POLL_SLICE_US;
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
        if (sliced && (int32_t)(now - slice_end) >= 0) {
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

// Receives a reply with interrupts masked, so an interrupt cannot move the
// start edge or the sample points. The first byte may take up to
// AM32_RESPONSE_TIMEOUT_US while the ESC writes flash, so that wait lets
// interrupts run between short slices. Once the reply has started, its bytes
// follow back to back with only half a stop bit between the stop-bit sample
// and the next start edge, so interrupts stay masked until the reply ends,
// AM32_INTER_BYTE_TIMEOUT_US passes without a start bit, or the reply runs
// past reply_budget_us() from its first start edge.
//
// Interrupts are therefore masked for at most one slice plus the reply, plus
// AM32_INTER_BYTE_TIMEOUT_US if it stops early: about 0.6 ms for an ACK,
// 5 ms for device info and 136 ms for a 259-byte read-back, comparable to the
// 134 ms already spent masked while sending a 258-byte SET_BUFFER payload. A
// reply whose bytes each arrive just inside the inter-byte timeout is cut
// off by the budget, after about 144 ms for a read-back.
//
// The function returns only once the ESC has stopped driving the line: after
// the last stop bit of a complete reply, or, after a failed one, once the line
// has stayed idle, so the next command cannot collide with the rest of it.
//
// Remaining risk: an interrupt that runs exactly as the first start edge
// arrives, at a slice boundary or between send_bytes and this function, and
// lasts longer than about one bit time moves the first byte's sample points
// out of their bits. The reply then fails as framing or wrong data and the
// command is retried.
static am32_reply_t __no_inline_not_in_flash_func(receive_bytes)(uint pin, uint8_t *data,
                                                                 uint16_t length,
                                                                 uint32_t released) {
    uint32_t interrupt_state = save_and_disable_interrupts();
    uint32_t high_at = released;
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
        if (wait_for_start(pin, &interrupt_state, &high_at, timeout, first, &edge)) {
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

static am32_reply_t receive_ack(uint pin, uint32_t released) {
    uint8_t response = 0;
    am32_reply_t reply = receive_bytes(pin, &response, 1, released);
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
    return receive_ack(pin, send_bytes(pin, packet, sizeof(packet)));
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
    return receive_ack(pin, send_bytes(pin, payload, (size_t)length + 2));
}

static am32_reply_t program_buffer(uint pin) {
    uint8_t packet[4] = {AM32_COMMAND_PROGRAM_FLASH, 0, 0, 0};
    append_crc(packet, 2);
    return receive_ack(pin, send_bytes(pin, packet, sizeof(packet)));
}

// Reads the chunk back after its address is set and compares it with data.
static am32_reply_t verify_flash(uint pin, const uint8_t *data, uint16_t length) {
    uint8_t command[4] = {AM32_COMMAND_READ_FLASH, (uint8_t)length, 0, 0};
    append_crc(command, 2);
    uint32_t released = send_bytes(pin, command, sizeof(command));

    uint8_t response[AM32_PROGRAM_CHUNK_SIZE + 3];
    am32_reply_t reply = receive_bytes(pin, response, (uint16_t)(length + 3), released);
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
    for (uint16_t i = 0; i < length; ++i) {
        if (response[i] != data[i]) {
            return (am32_reply_t){AM32_REPLY_MISMATCH, response[i], i};
        }
    }
    return reply;
}

static bool connect_motor(uint pin, uint8_t *device_info) {
    uint8_t handshake[17] = {0};
    handshake[8] = 13;
    handshake[9] = 66;
    handshake[16] = 0x7D;
    uint32_t released = send_bytes(pin, handshake, sizeof(handshake));
    return receive_bytes(pin, device_info, AM32_DEVICE_INFO_SIZE, released).result == AM32_REPLY_OK;
}

static bool target_matches(const uint8_t *device_info) {
    return device_info[0] == '4' && device_info[1] == '7' && device_info[2] == '1' &&
           device_info[3] == AM32_EXPECTED_PIN_CODE && device_info[4] == AM32_EXPECTED_FLASH_SIZE &&
           device_info[7] >= AM32_BOOTLOADER_PROTOCOL_MIN && device_info[8] == AM32_ACK;
}

static void run_all(void) {
    const uint8_t run_command[4] = {AM32_COMMAND_RUN, 0, 0, 0};
    for (uint8_t motor = 0; motor < NUM_MOTORS; ++motor) {
        send_bytes(motor_pins[motor], run_command, sizeof(run_command));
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
                          esc_firmware_update_error_t *error) {
    uint pin = motor_pins[motor];
    uint16_t address = (uint16_t)(0x1000u + offset);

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
            reply = verify_flash(pin, data, length);
        }
        if (reply.result == AM32_REPLY_OK) {
            return true;
        }
        *error = verifying ? ESC_FIRMWARE_UPDATE_ERROR_VERIFY : ESC_FIRMWARE_UPDATE_ERROR_PROGRAM;
        log_write_failure(motor, offset, attempt, step, reply);
    }
    return false;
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

    // Prove that every ESC that answers is the supported target before
    // writing the first byte. A wrong target therefore remains a fully
    // recoverable pre-write failure for the entire bank. A slot whose
    // bootloader never answers has no ESC to flash, so it is reported and
    // skipped; each report also keeps the host's status timeout alive.
    uint8_t present = 0;
    for (uint8_t motor = 0; motor < NUM_MOTORS; ++motor) {
        *failed_motor = motor;
        if (wait_for_motor(motor, error)) {
            present |= (uint8_t)(1u << motor);
        } else if (*error == ESC_FIRMWARE_UPDATE_ERROR_BOOTLOADER_CONNECT) {
            esc_firmware_update_send_status(ESC_FIRMWARE_UPDATE_STATUS_MOTOR_SKIPPED, motor,
                                            ESC_FIRMWARE_UPDATE_ERROR_BOOTLOADER_CONNECT, 0);
        } else {
            run_all();
            return false;
        }
    }
    if (present == 0) {
        *error = ESC_FIRMWARE_UPDATE_ERROR_BOOTLOADER_CONNECT;
        *failed_motor = UINT8_MAX;
        run_all();
        return false;
    }

    for (uint8_t motor = 0; motor < NUM_MOTORS; ++motor) {
        if ((present & (1u << motor)) == 0) {
            continue;
        }
        *failed_motor = motor;
        esc_firmware_update_send_status(ESC_FIRMWARE_UPDATE_STATUS_MOTOR_BEGIN, motor,
                                        ESC_FIRMWARE_UPDATE_ERROR_NONE, 0);
        for (uint16_t offset = 0; offset < image_size; offset += AM32_PROGRAM_CHUNK_SIZE) {
            uint16_t remaining = image_size - offset;
            uint16_t length =
                remaining < AM32_PROGRAM_CHUNK_SIZE ? remaining : AM32_PROGRAM_CHUNK_SIZE;
            // A failed program command may still have changed flash. Mark the
            // bank unsafe before issuing the first write, not after its ACK.
            *modified = true;
            if (!program_chunk(motor, &image[offset], offset, length, error)) {
                return false;
            }
            esc_firmware_update_send_status(ESC_FIRMWARE_UPDATE_STATUS_MOTOR_BEGIN, motor,
                                            ESC_FIRMWARE_UPDATE_ERROR_NONE,
                                            (uint32_t)offset + length);
        }
        esc_firmware_update_send_status(ESC_FIRMWARE_UPDATE_STATUS_MOTOR_DONE, motor,
                                        ESC_FIRMWARE_UPDATE_ERROR_NONE, image_size);
    }

    run_all();
    *error = ESC_FIRMWARE_UPDATE_ERROR_NONE;
    *failed_motor = UINT8_MAX;
    return true;
}
