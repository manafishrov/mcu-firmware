/* Standalone test of the real AM32 bank flasher against simulated ESC
 * bootloaders on a virtual one-wire UART, without the Pico SDK:
 * cc -std=c11 -Wall -Wextra -Werror -DAM32_BOOTLOADER_TEST \
 *   -Itests/am32_bootloader_mocks -Isrc tests/test_am32_bootloader.c \
 *   -o /tmp/test_am32_bootloader
 * /tmp/test_am32_bootloader
 * The guard keeps this translation unit inert in the Unity wildcard build.
 */
#ifdef AM32_BOOTLOADER_TEST
#include <assert.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "am32/bootloader.c"

#define PIN_COUNT 30
#define TEST_IMAGE_SIZE 600u
#define UART_BYTE_US (10u * AM32_BIT_TIME_US)
#define TURNAROUND_US 20u
/* The bootloader erases and writes a page before acknowledging PROGRAM_FLASH,
 * so that reply crosses several of the flasher's masked polling slices. */
#define PROGRAM_REPLY_US 3000u
/* Each read-back byte of FAULT_SLOW_READ starts 50 us before the flasher's
 * inter-byte timeout, counted from its stop-bit sample half a bit earlier. */
#define SLOW_READ_GAP_US (AM32_INTER_BYTE_TIMEOUT_US - AM32_HALF_BIT_TIME_US - 50u)
#define MAX_STATUSES 256
#define MAX_WARNINGS 8

typedef enum { ESC_ABSENT, ESC_PRESENT, ESC_WRONG_TARGET } esc_kind_t;

/* Misbehaviour after a successful handshake, to exercise failure reports. */
typedef enum {
    FAULT_NONE,
    FAULT_SILENT,            /* never replies again */
    FAULT_BAD_STOP_BIT,      /* replies with a low stop bit */
    FAULT_NAK_PROGRAM,       /* answers PROGRAM_FLASH with 0xC2, bad command */
    FAULT_CORRUPT_WRITE,     /* flips a bit in byte 5 of every write */
    FAULT_SHORT_READ,        /* stops a read-back reply after 100 bytes */
    FAULT_SLOW_READ,         /* leaves a gap just inside the inter-byte timeout
                                between read-back bytes */
    FAULT_READ_FRAMING_ONCE, /* first read-back has a low stop bit in byte 3,
                                then sends the rest of it */
} esc_fault_t;

typedef struct {
    esc_kind_t kind;
    esc_fault_t fault;
    bool response_bad_stop;
    int response_bad_stop_byte; /* -1, or the one byte with a low stop bit */
    uint32_t response_gap_us;   /* idle time between reply bytes */
    bool fault_used;
    unsigned collisions; /* Pico bits the ESC's own reply pulled low */
    bool line_high;      /* level the Pico drives while the pin is an output */
    int rx_slot;         /* -1 idle, 0 start bit, 1..8 data bits, 9 stop bit */
    uint64_t frame_start;
    uint64_t last_stop_end; /* end of the last stop bit the ESC decoded */
    uint8_t rx_value;
    unsigned framing_errors;
    uint8_t packet[AM32_PROGRAM_CHUNK_SIZE + 2];
    size_t packet_length;
    uint8_t response[AM32_PROGRAM_CHUNK_SIZE + 3];
    size_t response_length;
    uint64_t response_start;
    bool response_seen_low;
    bool expect_payload;
    uint16_t buffer_length;
    uint8_t buffer[AM32_PROGRAM_CHUNK_SIZE];
    uint16_t address;
    uint8_t flash[TEST_IMAGE_SIZE];
    unsigned writes;
    bool running;
} sim_esc_t;

typedef struct {
    esc_firmware_update_status_t status;
    uint8_t motor;
    esc_firmware_update_error_t error;
    uint32_t value;
} status_record_t;

static uint64_t now_us;
/* Simulated cost of each GPIO access, to expose timing that accumulates
 * per-bit overhead instead of following absolute deadlines. */
static uint32_t io_cost_us;
static bool pin_output[PIN_COUNT];
static sim_esc_t escs[PIN_COUNT];
static status_record_t statuses[MAX_STATUSES];
static size_t status_count;
static char warnings[MAX_WARNINGS][LOG_MAX_MESSAGE_SIZE + 1];
static size_t warning_count;
static uint32_t program_reply_us;
static uint32_t payload_reply_us;

/* Simulated interrupts. One interrupt at a time becomes pending at a time
 * the test chooses and runs, advancing the clock by its duration, at the
 * first simulated hardware access or unmask while interrupts are enabled. */
static bool interrupts_masked;
static uint64_t irq_pending_at;
static uint32_t irq_duration_us;
static bool irq_near_reply_start;
static int32_t irq_reply_offset_us; /* from the start edge of every reply */
static bool irq_on_reply_start_edge;
static unsigned irqs_taken;
static unsigned irqs_over_reply_start; /* interrupts running as a reply began */
/* Longest masked stretch since the Pico last drove the line, i.e. spent
 * listening, so long waits cannot hide behind the masked transmit time. */
static uint64_t masked_listen_since;
static uint64_t longest_masked_listen_us;

void log_warnf(const char *format, ...) {
    assert(warning_count < MAX_WARNINGS);
    va_list args;
    va_start(args, format);
    (void)vsnprintf(warnings[warning_count++], sizeof(warnings[0]), format, args);
    va_end(args);
}

void esc_firmware_update_send_status(esc_firmware_update_status_t status, uint8_t motor,
                                     esc_firmware_update_error_t error, uint32_t value) {
    assert(status_count < MAX_STATUSES);
    statuses[status_count++] = (status_record_t){status, motor, error, value};
}

static void take_pending_interrupt(void) {
    if (interrupts_masked || now_us < irq_pending_at) {
        return;
    }
    uint64_t start = now_us;
    irq_pending_at = UINT64_MAX;
    now_us += irq_duration_us;
    irqs_taken++;
    for (uint pin = 0; pin < PIN_COUNT; ++pin) {
        const sim_esc_t *esc = &escs[pin];
        if (esc->response_length > 0 && esc->response_start > start &&
            esc->response_start <= now_us) {
            irqs_over_reply_start++;
        }
    }
}

static void raise_interrupt(uint64_t at) {
    if (irq_duration_us > 0) {
        irq_pending_at = at;
    }
}

uint32_t save_and_disable_interrupts(void) {
    take_pending_interrupt();
    uint32_t state = interrupts_masked ? 1u : 0u;
    if (!interrupts_masked) {
        masked_listen_since = now_us;
    }
    interrupts_masked = true;
    return state;
}
void restore_interrupts(uint32_t state) {
    if (interrupts_masked && state == 0) {
        uint64_t listened = now_us - masked_listen_since;
        if (listened > longest_masked_listen_us) {
            longest_masked_listen_us = listened;
        }
    }
    interrupts_masked = state != 0;
    take_pending_interrupt();
}
static void driving_line(void) {
    masked_listen_since = now_us;
}
/* Every clock read advances time so the flasher's polling loops terminate. */
uint32_t time_us_32(void) {
    take_pending_interrupt();
    return (uint32_t)now_us++;
}
void busy_wait_us_32(uint32_t delay_us) {
    take_pending_interrupt();
    now_us += delay_us;
}
void sleep_ms(uint32_t ms) {
    take_pending_interrupt();
    now_us += (uint64_t)ms * 1000u;
}
void gpio_pull_up(uint pin) {
    (void)pin;
}
void gpio_disable_pulls(uint pin) {
    (void)pin;
}

/* The ESC answers on its own clock: a fixed time after the last stop bit it
 * received, however late the Pico releases the line. */
static void respond_after(sim_esc_t *esc, const uint8_t *data, size_t length, uint32_t delay_us) {
    memcpy(esc->response, data, length);
    esc->response_length = length;
    esc->response_start = esc->last_stop_end + delay_us;
    esc->response_seen_low = false;
    esc->response_bad_stop = false;
    esc->response_bad_stop_byte = -1;
    esc->response_gap_us = 0;
    if (irq_near_reply_start) {
        raise_interrupt((uint64_t)((int64_t)esc->response_start + irq_reply_offset_us));
    }
}

static void respond(sim_esc_t *esc, const uint8_t *data, size_t length) {
    respond_after(esc, data, length, TURNAROUND_US);
}

static void respond_ack(sim_esc_t *esc) {
    const uint8_t ack = AM32_ACK;
    respond(esc, &ack, 1);
}

static bool packet_crc_ok(const sim_esc_t *esc) {
    size_t payload = esc->packet_length - 2;
    uint16_t crc = crc16(esc->packet, payload);
    return esc->packet[payload] == (uint8_t)crc && esc->packet[payload + 1] == (uint8_t)(crc >> 8);
}

static void process_packet(sim_esc_t *esc) {
    const uint8_t *packet = esc->packet;
    if (esc->framing_errors > 0 || esc->packet_length < 4) {
        return;
    }
    if (esc->packet_length == 17 && packet[8] == 13 && packet[9] == 66 && packet[16] == 0x7D) {
        uint8_t info[AM32_DEVICE_INFO_SIZE] = {
            '4', '7', '1', AM32_EXPECTED_PIN_CODE, AM32_EXPECTED_FLASH_SIZE, 0, 0, 1, AM32_ACK,
        };
        if (esc->kind == ESC_WRONG_TARGET) {
            info[3] = AM32_EXPECTED_PIN_CODE + 1;
        }
        respond(esc, info, sizeof(info));
        return;
    }
    if (esc->fault == FAULT_SILENT) {
        return;
    }
    if (!packet_crc_ok(esc)) {
        const uint8_t bad_crc = 0xC1u;
        esc->expect_payload = false;
        respond(esc, &bad_crc, 1);
        return;
    }
    if (esc->expect_payload) {
        assert(esc->packet_length == (size_t)esc->buffer_length + 2);
        memcpy(esc->buffer, packet, esc->buffer_length);
        esc->expect_payload = false;
        const uint8_t ack = AM32_ACK;
        respond_after(esc, &ack, 1, payload_reply_us);
        if (payload_reply_us != TURNAROUND_US) {
            raise_interrupt(now_us);
        }
        return;
    }
    switch (packet[0]) {
    case AM32_COMMAND_SET_ADDRESS:
        esc->address = (uint16_t)((packet[2] << 8) | packet[3]);
        respond_ack(esc);
        break;
    case AM32_COMMAND_SET_BUFFER:
        esc->buffer_length = packet[2] == 1 ? AM32_PROGRAM_CHUNK_SIZE : packet[3];
        esc->expect_payload = true;
        break;
    case AM32_COMMAND_PROGRAM_FLASH: {
        size_t offset = (size_t)esc->address - 0x1000u;
        assert(offset + esc->buffer_length <= TEST_IMAGE_SIZE);
        if (esc->fault == FAULT_NAK_PROGRAM) {
            const uint8_t bad_command = 0xC2u;
            respond(esc, &bad_command, 1);
            break;
        }
        memcpy(&esc->flash[offset], esc->buffer, esc->buffer_length);
        if (esc->fault == FAULT_CORRUPT_WRITE) {
            esc->flash[offset + 5] ^= 0x01u;
        }
        esc->writes++;
        const uint8_t ack = AM32_ACK;
        respond_after(esc, &ack, 1, program_reply_us);
        break;
    }
    case AM32_COMMAND_READ_FLASH: {
        size_t length = packet[1] == 0 ? AM32_PROGRAM_CHUNK_SIZE : packet[1];
        size_t offset = (size_t)esc->address - 0x1000u;
        uint8_t response[AM32_PROGRAM_CHUNK_SIZE + 3];
        memcpy(response, &esc->flash[offset], length);
        append_crc(response, length);
        response[length + 2] = AM32_ACK;
        respond(esc, response, esc->fault == FAULT_SHORT_READ ? 100 : length + 3);
        if (esc->fault == FAULT_SLOW_READ) {
            esc->response_gap_us = SLOW_READ_GAP_US;
        }
        if (esc->fault == FAULT_READ_FRAMING_ONCE && !esc->fault_used) {
            esc->fault_used = true;
            esc->response_bad_stop_byte = 3;
        }
        break;
    }
    case AM32_COMMAND_RUN:
        esc->running = true;
        break;
    default:
        assert(!"unexpected bootloader command");
    }
}

/* The ESC sends its reply on its own clock, whatever the Pico does. */
static uint64_t reply_byte_period(const sim_esc_t *esc) {
    return UART_BYTE_US + esc->response_gap_us;
}

static bool esc_transmitting(const sim_esc_t *esc, uint64_t at) {
    return esc->response_length > 0 && at >= esc->response_start &&
           at < esc->response_start + esc->response_length * reply_byte_period(esc);
}

/* Level the ESC drives at `at`; high when it is not transmitting. */
static bool esc_level(const sim_esc_t *esc, uint64_t at) {
    if (!esc_transmitting(esc, at)) {
        return true;
    }
    uint64_t elapsed = at - esc->response_start;
    size_t byte = (size_t)(elapsed / reply_byte_period(esc));
    uint64_t within = elapsed % reply_byte_period(esc);
    if (within >= UART_BYTE_US) {
        return true; /* gap between bytes */
    }
    uint32_t slot = (uint32_t)within / AM32_BIT_TIME_US;
    if (slot == 0) {
        return false;
    }
    if (slot > 8) {
        return !esc->response_bad_stop && esc->response_bad_stop_byte != (int)byte;
    }
    return ((esc->response[byte] >> (slot - 1)) & 1u) != 0;
}

/* Sample the Pico's output like a UART receiver: mid-bit points timed from
 * the start edge, each seeing the level held just before `until`. */
static void sample_until(sim_esc_t *esc, uint64_t until) {
    while (esc->rx_slot >= 0) {
        uint64_t at =
            esc->frame_start + AM32_HALF_BIT_TIME_US + (uint64_t)esc->rx_slot * AM32_BIT_TIME_US;
        if (at >= until) {
            return;
        }
        if (esc->rx_slot == 0) {
            if (esc->line_high) {
                esc->framing_errors++;
                esc->rx_slot = -1;
                return;
            }
        } else if (esc->rx_slot <= 8) {
            esc->rx_value |= (uint8_t)((esc->line_high ? 1u : 0u) << (esc->rx_slot - 1));
        } else {
            if (esc->line_high) {
                assert(esc->packet_length < sizeof(esc->packet));
                esc->packet[esc->packet_length++] = esc->rx_value;
                esc->last_stop_end = esc->frame_start + 10u * AM32_BIT_TIME_US;
            } else {
                esc->framing_errors++;
            }
            esc->rx_slot = -1;
            return;
        }
        esc->rx_slot++;
    }
}

void gpio_init(uint pin) {
    pin_output[pin] = false;
}

static void process_command(sim_esc_t *esc) {
    bool handshake = esc->packet_length == 17;
    process_packet(esc);
    if (!handshake && esc->fault == FAULT_BAD_STOP_BIT) {
        esc->response_bad_stop = true;
    }
}

void gpio_set_dir(uint pin, bool out) {
    take_pending_interrupt();
    driving_line();
    sim_esc_t *esc = &escs[pin];
    if (!out && pin_output[pin]) {
        sample_until(esc, now_us);
        assert(esc->rx_slot == -1);
        if (esc->kind != ESC_ABSENT && (esc->packet_length > 0 || esc->framing_errors > 0)) {
            process_command(esc);
        }
        esc->packet_length = 0;
        esc->framing_errors = 0;
    }
    pin_output[pin] = out;
}

/* Decode the Pico's bit-banged frames by time: start bit, eight LSB-first
 * data bits, stop bit, each sampled at its mid-point. */
void gpio_put(uint pin, bool value) {
    take_pending_interrupt();
    driving_line();
    sim_esc_t *esc = &escs[pin];
    sample_until(esc, now_us);
    /* The bus is wired-AND. A low bit driven over the ESC's own reply
     * corrupts both, and the ESC, busy sending, drops the whole command. */
    if (pin_output[pin] && !value && esc_transmitting(esc, now_us)) {
        esc->collisions++;
        esc->framing_errors++;
    }
    if (pin_output[pin] && esc->rx_slot == -1 && esc->line_high && !value) {
        esc->rx_slot = 0;
        esc->rx_value = 0;
        esc->frame_start = now_us;
    }
    esc->line_high = value;
    now_us += io_cost_us;
}

static bool line_level(const sim_esc_t *esc, uint pin, uint64_t at) {
    bool pico_level = !pin_output[pin] || esc->line_high;
    return pico_level && esc_level(esc, at);
}

bool gpio_get(uint pin) {
    take_pending_interrupt();
    sim_esc_t *esc = &escs[pin];
    uint64_t at = now_us;
    now_us += io_cost_us;
    bool level = line_level(esc, pin, at);
    if (!level && !esc->response_seen_low) {
        /* An interrupt arriving just as the Pico sees the start edge. */
        esc->response_seen_low = true;
        if (irq_on_reply_start_edge) {
            raise_interrupt(at);
            take_pending_interrupt();
        }
    }
    return level;
}

static uint8_t image[TEST_IMAGE_SIZE];

static void reset_bench(const esc_kind_t kinds[NUM_MOTORS]) {
    memset(escs, 0, sizeof(escs));
    memset(pin_output, 0, sizeof(pin_output));
    status_count = 0;
    warning_count = 0;
    now_us = 0;
    io_cost_us = 0;
    program_reply_us = PROGRAM_REPLY_US;
    payload_reply_us = TURNAROUND_US;
    interrupts_masked = false;
    irq_pending_at = UINT64_MAX;
    irq_duration_us = 0;
    irq_near_reply_start = false;
    irq_reply_offset_us = 0;
    irq_on_reply_start_edge = false;
    irqs_taken = 0;
    irqs_over_reply_start = 0;
    masked_listen_since = 0;
    longest_masked_listen_us = 0;
    for (uint pin = 0; pin < PIN_COUNT; ++pin) {
        escs[pin].rx_slot = -1;
        escs[pin].line_high = true;
        memset(escs[pin].flash, 0xFF, sizeof(escs[pin].flash));
    }
    for (uint8_t motor = 0; motor < NUM_MOTORS; ++motor) {
        escs[motor_pins[motor]].kind = kinds[motor];
    }
}

static bool flash(esc_firmware_update_error_t *error, uint8_t *failed_motor, bool *modified) {
    return am32_bootloader_flash_all(image, TEST_IMAGE_SIZE, error, failed_motor, modified);
}

static size_t count_status(esc_firmware_update_status_t status, uint8_t motor) {
    size_t count = 0;
    for (size_t i = 0; i < status_count; ++i) {
        if (statuses[i].status == status && statuses[i].motor == motor) {
            count++;
        }
    }
    return count;
}

static size_t first_status(esc_firmware_update_status_t status) {
    for (size_t i = 0; i < status_count; ++i) {
        if (statuses[i].status == status) {
            return i;
        }
    }
    return status_count;
}

static void test_flashes_only_the_escs_that_answer(void) {
    esc_kind_t kinds[NUM_MOTORS] = {ESC_ABSENT, ESC_ABSENT, ESC_ABSENT, ESC_ABSENT,
                                    ESC_ABSENT, ESC_ABSENT, ESC_ABSENT, ESC_PRESENT};
    reset_bench(kinds);
    esc_firmware_update_error_t error = ESC_FIRMWARE_UPDATE_ERROR_VERIFY;
    uint8_t failed_motor = 0;
    bool modified = false;

    assert(flash(&error, &failed_motor, &modified));
    assert(error == ESC_FIRMWARE_UPDATE_ERROR_NONE && failed_motor == UINT8_MAX && modified);
    assert(memcmp(escs[21].flash, image, TEST_IMAGE_SIZE) == 0 && escs[21].running);
    for (uint8_t motor = 0; motor < NUM_MOTORS - 1; ++motor) {
        assert(count_status(ESC_FIRMWARE_UPDATE_STATUS_MOTOR_SKIPPED, motor) == 1);
        assert(count_status(ESC_FIRMWARE_UPDATE_STATUS_MOTOR_BEGIN, motor) == 0);
        assert(count_status(ESC_FIRMWARE_UPDATE_STATUS_MOTOR_DONE, motor) == 0);
    }
    for (size_t i = 0; i < status_count; ++i) {
        if (statuses[i].status == ESC_FIRMWARE_UPDATE_STATUS_MOTOR_SKIPPED) {
            assert(statuses[i].error == ESC_FIRMWARE_UPDATE_ERROR_BOOTLOADER_CONNECT);
        }
    }
    assert(count_status(ESC_FIRMWARE_UPDATE_STATUS_MOTOR_SKIPPED, 7) == 0);
    assert(count_status(ESC_FIRMWARE_UPDATE_STATUS_MOTOR_DONE, 7) == 1);
    assert(warning_count == 0);
    /* Every skip is reported during the pre-write check, before any write. */
    size_t first_begin = first_status(ESC_FIRMWARE_UPDATE_STATUS_MOTOR_BEGIN);
    for (size_t i = first_begin; i < status_count; ++i) {
        assert(statuses[i].status != ESC_FIRMWARE_UPDATE_STATUS_MOTOR_SKIPPED);
    }
}

static void test_fails_without_writing_when_no_esc_answers(void) {
    esc_kind_t kinds[NUM_MOTORS] = {ESC_ABSENT, ESC_ABSENT, ESC_ABSENT, ESC_ABSENT,
                                    ESC_ABSENT, ESC_ABSENT, ESC_ABSENT, ESC_ABSENT};
    reset_bench(kinds);
    esc_firmware_update_error_t error = ESC_FIRMWARE_UPDATE_ERROR_NONE;
    uint8_t failed_motor = 0;
    bool modified = true;

    assert(!flash(&error, &failed_motor, &modified));
    assert(error == ESC_FIRMWARE_UPDATE_ERROR_BOOTLOADER_CONNECT);
    assert(failed_motor == UINT8_MAX && !modified);
    assert(first_status(ESC_FIRMWARE_UPDATE_STATUS_MOTOR_BEGIN) == status_count);
    for (uint8_t motor = 0; motor < NUM_MOTORS; ++motor) {
        assert(count_status(ESC_FIRMWARE_UPDATE_STATUS_MOTOR_SKIPPED, motor) == 1);
    }
    /* Waiting 50 ms for a reply holds interrupts off one slice at a time. */
    assert(longest_masked_listen_us <= AM32_START_POLL_SLICE_US + 5u);
}

static void test_wrong_target_stops_the_bank_before_any_write(void) {
    esc_kind_t kinds[NUM_MOTORS] = {ESC_PRESENT, ESC_ABSENT, ESC_ABSENT, ESC_ABSENT,
                                    ESC_ABSENT,  ESC_ABSENT, ESC_ABSENT, ESC_WRONG_TARGET};
    reset_bench(kinds);
    esc_firmware_update_error_t error = ESC_FIRMWARE_UPDATE_ERROR_NONE;
    uint8_t failed_motor = 0;
    bool modified = true;

    assert(!flash(&error, &failed_motor, &modified));
    assert(error == ESC_FIRMWARE_UPDATE_ERROR_WRONG_TARGET);
    assert(failed_motor == 7 && !modified);
    assert(escs[motor_pins[0]].writes == 0 && escs[motor_pins[0]].running);
    assert(escs[motor_pins[7]].writes == 0);
    assert(first_status(ESC_FIRMWARE_UPDATE_STATUS_MOTOR_BEGIN) == status_count);
    assert(warning_count == 1);
    assert(strcmp(warnings[0], "ESC 8 bootloader is not the supported target; device info "
                               "34 37 31 15 1F 00 00 01 30") == 0);
}

static void test_full_bank_flashes_every_esc_without_skips(void) {
    esc_kind_t kinds[NUM_MOTORS] = {ESC_PRESENT, ESC_PRESENT, ESC_PRESENT, ESC_PRESENT,
                                    ESC_PRESENT, ESC_PRESENT, ESC_PRESENT, ESC_PRESENT};
    reset_bench(kinds);
    esc_firmware_update_error_t error = ESC_FIRMWARE_UPDATE_ERROR_VERIFY;
    uint8_t failed_motor = 0;
    bool modified = false;

    assert(flash(&error, &failed_motor, &modified));
    assert(error == ESC_FIRMWARE_UPDATE_ERROR_NONE && modified);
    assert(first_status(ESC_FIRMWARE_UPDATE_STATUS_MOTOR_SKIPPED) == status_count);
    for (uint8_t motor = 0; motor < NUM_MOTORS; ++motor) {
        assert(memcmp(escs[motor_pins[motor]].flash, image, TEST_IMAGE_SIZE) == 0);
        assert(escs[motor_pins[motor]].running);
        assert(count_status(ESC_FIRMWARE_UPDATE_STATUS_MOTOR_DONE, motor) == 1);
    }
    assert(warning_count == 0);
}

static void assert_full_bank_flashes(void) {
    esc_firmware_update_error_t error = ESC_FIRMWARE_UPDATE_ERROR_VERIFY;
    uint8_t failed_motor = 0;
    bool modified = false;

    assert(flash(&error, &failed_motor, &modified));
    assert(error == ESC_FIRMWARE_UPDATE_ERROR_NONE && failed_motor == UINT8_MAX);
    for (uint8_t motor = 0; motor < NUM_MOTORS; ++motor) {
        assert(memcmp(escs[motor_pins[motor]].flash, image, TEST_IMAGE_SIZE) == 0);
        assert(escs[motor_pins[motor]].writes == (TEST_IMAGE_SIZE + 255u) / 256u);
        assert(escs[motor_pins[motor]].collisions == 0);
    }
}

/* A few microseconds of overhead per GPIO access is a tenth of a bit, but
 * chained relative waits accumulate it into a whole-bit error by the stop
 * bit (the previous implementation fails here from 3 us per access).
 * Absolute per-byte deadlines keep every bit in its slot, both ways. */
static void test_bit_timing_does_not_accumulate_per_bit_overhead(void) {
    esc_kind_t kinds[NUM_MOTORS] = {ESC_PRESENT, ESC_PRESENT, ESC_PRESENT, ESC_PRESENT,
                                    ESC_PRESENT, ESC_PRESENT, ESC_PRESENT, ESC_PRESENT};
    reset_bench(kinds);
    io_cost_us = 5;
    assert_full_bank_flashes();
}

/* The bench ESCs start their ACK 275-423 us after the payload. Timer
 * callbacks pending after a 134 ms transmit must not hide that edge. */
static void test_pending_interrupt_waits_for_payload_ack(void) {
    const uint32_t delays[] = {275, 420};
    for (size_t i = 0; i < sizeof(delays) / sizeof(delays[0]); ++i) {
        esc_kind_t kinds[NUM_MOTORS] = {ESC_PRESENT, ESC_PRESENT, ESC_PRESENT, ESC_PRESENT,
                                        ESC_PRESENT, ESC_PRESENT, ESC_PRESENT, ESC_PRESENT};
        reset_bench(kinds);
        payload_reply_us = delays[i];
        irq_duration_us = 480;
        assert_full_bank_flashes();
        assert(irqs_taken > 0 && irqs_over_reply_start == 0 && warning_count == 0);
    }
}

static void test_bit_timing_survives_timer_wrap(void) {
    esc_kind_t kinds[NUM_MOTORS] = {ESC_PRESENT, ESC_PRESENT, ESC_PRESENT, ESC_PRESENT,
                                    ESC_PRESENT, ESC_PRESENT, ESC_PRESENT, ESC_PRESENT};
    reset_bench(kinds);
    /* The 32-bit microsecond timer wraps during the first handshake. */
    now_us = UINT32_MAX - (uint64_t)AM32_BOOTLOADER_ENTRY_MS * 1000u - 100u;
    assert_full_bank_flashes();
}

/* A reply's bytes follow each other back to back, so the next start edge
 * comes half a stop bit after the Pico samples the stop bit. An interrupt
 * there that outlasts the half bit would make the Pico see the edge late and
 * sample every bit of the next byte in the wrong slot. */
static void test_interrupt_between_reply_bytes_waits_for_the_reply(void) {
    esc_kind_t kinds[NUM_MOTORS] = {ESC_PRESENT, ESC_PRESENT, ESC_PRESENT, ESC_PRESENT,
                                    ESC_PRESENT, ESC_PRESENT, ESC_PRESENT, ESC_PRESENT};
    reset_bench(kinds);
    irq_duration_us = 35;
    irq_near_reply_start = true;
    irq_reply_offset_us = (int32_t)UART_BYTE_US - 2;
    assert_full_bank_flashes();
    assert(warning_count == 0 && irqs_taken > 0);
}

/* An interrupt taken after the Pico sees the start bit, but before it times
 * the edge and masks interrupts, would shift every sample point of the byte. */
static void test_interrupt_at_the_start_edge_waits_for_the_reply(void) {
    esc_kind_t kinds[NUM_MOTORS] = {ESC_PRESENT, ESC_PRESENT, ESC_PRESENT, ESC_PRESENT,
                                    ESC_PRESENT, ESC_PRESENT, ESC_PRESENT, ESC_PRESENT};
    reset_bench(kinds);
    irq_duration_us = 35;
    irq_on_reply_start_edge = true;
    assert_full_bank_flashes();
    assert(warning_count == 0 && irqs_taken > 0);
}

/* While the ESC writes flash, the Pico briefly enables interrupts between
 * masked polling slices. A reply that starts while an interrupt runs there
 * is placed in the middle of that opening, close enough for every sample
 * point. The sweep moves the reply across a whole slice. */
static void test_reply_starting_during_an_interrupt_between_slices(void) {
    unsigned hidden_edges = 0;
    for (uint32_t delay = 0; delay <= AM32_START_POLL_SLICE_US + 10u; ++delay) {
        esc_kind_t kinds[NUM_MOTORS] = {ESC_PRESENT, ESC_PRESENT, ESC_PRESENT, ESC_PRESENT,
                                        ESC_PRESENT, ESC_PRESENT, ESC_PRESENT, ESC_PRESENT};
        reset_bench(kinds);
        program_reply_us = PROGRAM_REPLY_US + delay;
        irq_duration_us = 28;
        irq_near_reply_start = true;
        irq_reply_offset_us = -20;
        assert_full_bank_flashes();
        assert(warning_count == 0);
        hidden_edges += irqs_over_reply_start;
    }
    assert(hidden_edges > 0);
}

typedef struct {
    esc_fault_t fault;
    esc_firmware_update_error_t error;
    const char *detail;
} failure_case_t;

/* A failed chunk reports one line per attempt naming the ESC, offset,
 * attempt, step and reply, while the USB status keeps its meaning. */
static void test_failed_writes_log_the_step_and_reply(void) {
    const failure_case_t cases[] = {
        {FAULT_SILENT, ESC_FIRMWARE_UPDATE_ERROR_PROGRAM,
         "set_address got no reply (no start bit) at byte 0"},
        {FAULT_BAD_STOP_BIT, ESC_FIRMWARE_UPDATE_ERROR_PROGRAM,
         "set_address framing error (start/stop bit) at byte 0"},
        {FAULT_NAK_PROGRAM, ESC_FIRMWARE_UPDATE_ERROR_PROGRAM,
         "program replied 0xC2, not ACK 0x30"},
        {FAULT_CORRUPT_WRITE, ESC_FIRMWARE_UPDATE_ERROR_VERIFY,
         "verify read-back differs at byte 5 (0x27)"},
        {FAULT_SHORT_READ, ESC_FIRMWARE_UPDATE_ERROR_VERIFY,
         "verify got no reply (no start bit) at byte 100"},
    };
    for (size_t c = 0; c < sizeof(cases) / sizeof(cases[0]); ++c) {
        esc_kind_t kinds[NUM_MOTORS] = {ESC_PRESENT, ESC_PRESENT, ESC_PRESENT, ESC_PRESENT,
                                        ESC_PRESENT, ESC_PRESENT, ESC_PRESENT, ESC_PRESENT};
        reset_bench(kinds);
        escs[motor_pins[2]].fault = cases[c].fault;
        esc_firmware_update_error_t error = ESC_FIRMWARE_UPDATE_ERROR_NONE;
        uint8_t failed_motor = 0;
        bool modified = false;

        assert(!flash(&error, &failed_motor, &modified));
        assert(error == cases[c].error && failed_motor == 2 && modified);
        assert(statuses[status_count - 1].status == ESC_FIRMWARE_UPDATE_STATUS_MOTOR_BEGIN);
        assert(warning_count == AM32_PROGRAM_ATTEMPTS);
        for (unsigned attempt = 0; attempt < AM32_PROGRAM_ATTEMPTS; ++attempt) {
            char expected[LOG_MAX_MESSAGE_SIZE + 1];
            (void)snprintf(expected, sizeof(expected), "ESC 3 offset 0 attempt %u/3: %s",
                           attempt + 1u, cases[c].detail);
            assert(strcmp(warnings[attempt], expected) == 0);
        }
    }
}

/* A reply that stops mid-way releases interrupts after the short inter-byte
 * timeout, not after the 50 ms wait for a first byte. */
static void test_reply_that_stops_early_releases_interrupts_quickly(void) {
    esc_kind_t kinds[NUM_MOTORS] = {ESC_PRESENT, ESC_ABSENT, ESC_ABSENT, ESC_ABSENT,
                                    ESC_ABSENT,  ESC_ABSENT, ESC_ABSENT, ESC_ABSENT};
    reset_bench(kinds);
    escs[motor_pins[0]].fault = FAULT_SHORT_READ;
    esc_firmware_update_error_t error = ESC_FIRMWARE_UPDATE_ERROR_NONE;
    uint8_t failed_motor = UINT8_MAX;
    bool modified = false;

    assert(!flash(&error, &failed_motor, &modified));
    assert(error == ESC_FIRMWARE_UPDATE_ERROR_VERIFY && failed_motor == 0);
    uint64_t short_reply_us = 100u * UART_BYTE_US;
    assert(longest_masked_listen_us >= short_reply_us);
    assert(longest_masked_listen_us <=
           short_reply_us + AM32_INTER_BYTE_TIMEOUT_US + AM32_START_POLL_SLICE_US);
}

/* A reply whose bytes each start just inside the inter-byte timeout would
 * keep interrupts masked for 374 ms on a read-back. It is cut off once it
 * outlasts its nominal length by more than the clock tolerance and one
 * stall, counted from its first start edge. Such a stream also outlasts the
 * idle wait, which is bounded by the longest valid reply, so the retries
 * meet the rest of it and fail too. */
static void test_slow_reply_is_cut_off_at_its_deadline(void) {
    esc_kind_t kinds[NUM_MOTORS] = {ESC_PRESENT, ESC_ABSENT, ESC_ABSENT, ESC_ABSENT,
                                    ESC_ABSENT,  ESC_ABSENT, ESC_ABSENT, ESC_ABSENT};
    reset_bench(kinds);
    escs[motor_pins[0]].fault = FAULT_SLOW_READ;
    esc_firmware_update_error_t error = ESC_FIRMWARE_UPDATE_ERROR_NONE;
    uint8_t failed_motor = UINT8_MAX;
    bool modified = false;

    assert(!flash(&error, &failed_motor, &modified));
    assert(error != ESC_FIRMWARE_UPDATE_ERROR_NONE && failed_motor == 0);
    uint32_t nominal = (AM32_PROGRAM_CHUNK_SIZE + 3u) * UART_BYTE_US;
    uint32_t budget = nominal + nominal / 16u + AM32_INTER_BYTE_TIMEOUT_US;
    /* The last byte that may start is the one that still ends in budget. */
    unsigned cut_at = (budget - UART_BYTE_US) / (UART_BYTE_US + SLOW_READ_GAP_US) + 1u;
    char expected[LOG_MAX_MESSAGE_SIZE + 1];
    (void)snprintf(expected, sizeof(expected),
                   "ESC 1 offset 0 attempt 1/3: verify reply too slow (deadline) at byte %u",
                   cut_at);
    assert(warning_count == AM32_PROGRAM_ATTEMPTS && strcmp(warnings[0], expected) == 0);
    assert(longest_masked_listen_us <= budget + AM32_START_POLL_SLICE_US);
}

/* A framing error early in a 259-byte read-back ends the Pico's reply while
 * the ESC keeps sending the rest for another 130 ms. A retry that drives the
 * wire then collides with it and is lost. The flasher waits for the line to
 * go idle, so the retry gets through. */
static void test_retry_waits_for_the_rest_of_a_failed_reply(void) {
    esc_kind_t kinds[NUM_MOTORS] = {ESC_PRESENT, ESC_ABSENT, ESC_ABSENT, ESC_ABSENT,
                                    ESC_ABSENT,  ESC_ABSENT, ESC_ABSENT, ESC_ABSENT};
    reset_bench(kinds);
    sim_esc_t *esc = &escs[motor_pins[0]];
    esc->fault = FAULT_READ_FRAMING_ONCE;
    esc_firmware_update_error_t error = ESC_FIRMWARE_UPDATE_ERROR_VERIFY;
    uint8_t failed_motor = 0;
    bool modified = false;

    bool flashed = flash(&error, &failed_motor, &modified);
    assert(esc->collisions == 0);
    assert(flashed && error == ESC_FIRMWARE_UPDATE_ERROR_NONE);
    assert(memcmp(esc->flash, image, TEST_IMAGE_SIZE) == 0 && esc->running);
    assert(warning_count == 1);
    assert(strcmp(warnings[0], "ESC 1 offset 0 attempt 1/3: verify framing error "
                               "(start/stop bit) at byte 3") == 0);
}

int main(void) {
    for (size_t i = 0; i < TEST_IMAGE_SIZE; ++i) {
        image[i] = (uint8_t)(i * 7u + 3u);
    }
    test_flashes_only_the_escs_that_answer();
    test_fails_without_writing_when_no_esc_answers();
    test_wrong_target_stops_the_bank_before_any_write();
    test_full_bank_flashes_every_esc_without_skips();
    test_bit_timing_does_not_accumulate_per_bit_overhead();
    test_pending_interrupt_waits_for_payload_ack();
    test_bit_timing_survives_timer_wrap();
    test_interrupt_between_reply_bytes_waits_for_the_reply();
    test_interrupt_at_the_start_edge_waits_for_the_reply();
    test_reply_starting_during_an_interrupt_between_slices();
    test_failed_writes_log_the_step_and_reply();
    test_reply_that_stops_early_releases_interrupts_quickly();
    test_slow_reply_is_cut_off_at_its_deadline();
    test_retry_waits_for_the_rest_of_a_failed_reply();
    puts("AM32 bootloader tests passed");
    return 0;
}
#endif
