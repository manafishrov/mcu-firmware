/* Standalone test of the real ESC flasher against simulated AM32 and BLHeli
 * bootloaders on a virtual one-wire UART, without the Pico SDK. `make test`
 * builds and runs it.
 * The guard keeps this translation unit inert in the Unity wildcard build.
 */
#ifdef ESC_BOOTLOADER_TEST
#include <assert.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "am32.c"
#include "bank.c"
#include "bluejay.c"
#include "wire.c"

#define PIN_COUNT 30
#define TEST_IMAGE_SIZE 2048u
#define TEST_LAYOUT 0x7Eu
#define FLASH_PAGE_SIZE 1024u
#define FLASH_SIZE (TEST_IMAGE_SIZE + FLASH_PAGE_SIZE) /* application, then settings */
#define FLASH_WORD 4u
/* A power cut can fall in any word that decides what the ESC does next, and in
 * every sixteenth word of the rest of the application. */
#define COARSE_STEP 64u
#define BOOTLOADER_VERSION 20u
#define NEVER_CUT UINT32_MAX
#define NAME_OFFSET (TEST_IMAGE_SIZE - AM32_BOARD_NAME_SIZE)
#define UART_BYTE_US (10u * WIRE_BIT_TIME_US)
#define TURNAROUND_US 20u
/* The bootloader erases and writes a page before acknowledging PROGRAM_FLASH,
 * so that reply crosses several of the flasher's masked polling slices. */
#define PROGRAM_REPLY_US 3000u
/* Each read-back byte of FAULT_SLOW_READ starts 50 us before the flasher's
 * inter-byte timeout, counted from its stop-bit sample half a bit earlier. */
#define SLOW_READ_GAP_US (WIRE_INTER_BYTE_TIMEOUT_US - WIRE_HALF_BIT_TIME_US - 50u)
#define MAX_STATUSES 256
#define BLHELI_FLASH_SIZE 0x4000u
#define MAX_WARNINGS 8

typedef enum { ESC_ABSENT, ESC_PRESENT, ESC_WRONG_TARGET, ESC_BLHELI } esc_kind_t;

/* Misbehaviour once the ESC is locked, to exercise failure reports. */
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
    bool fault_from_start; /* also misbehave before the ESC is locked */
    bool lock_verified;
    bool refuse_reads;          /* answers every flash read with a bad CRC */
    bool dead;                  /* lost power */
    uint32_t steps_to_cut;      /* flash steps left until it loses power */
    unsigned lose_ack_of_write; /* counted from 1; 0 for none */
    unsigned doubt_write;       /* its first read-back is damaged */
    unsigned damage_payloads;   /* payloads still to arrive with a flipped bit */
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
    uint8_t packet[WIRE_CHUNK_SIZE + 2];
    size_t packet_length;
    uint8_t response[WIRE_CHUNK_SIZE + 3];
    size_t response_length;
    uint64_t response_start;
    bool response_seen_low;
    bool expect_payload;
    uint16_t buffer_length;
    uint8_t buffer[WIRE_CHUNK_SIZE];
    uint16_t address;
    uint8_t flash[FLASH_SIZE];
    unsigned writes;
    bool running;
    /* BLHeli bootloader only */
    const bluejay_chip_t *chip;
    bool connected;
    uint8_t signature;   /* reported, if not that of the chip */
    uint16_t unreadable; /* address whose reads fail, or 0 */
    bool unlucky;        /* lost power in a moment nothing can protect */
    uint8_t code[BLHELI_FLASH_SIZE];
    bool written[BLHELI_FLASH_SIZE]; /* since the last erase of its page */
    uint8_t received[WIRE_CHUNK_SIZE + 2];
    size_t received_length;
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
static bool skip_empty_slots;           /* passes the wait for absent ESCs quickly */
static bool replace_when_first_is_done; /* swaps the last ESC for another board */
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

/* Gives an ESC a board name, padded with zeros like a real image. */
static void store_name(uint8_t motor, const char *name) {
    uint8_t *stored = &escs[motor_pins[motor]].flash[NAME_OFFSET];
    memset(stored, 0, AM32_BOARD_NAME_SIZE);
    memcpy(stored, name, strlen(name));
}

void esc_firmware_update_send_status(esc_firmware_update_status_t status, uint8_t motor,
                                     esc_firmware_update_error_t error, uint32_t value) {
    assert(status_count < MAX_STATUSES);
    statuses[status_count++] = (status_record_t){status, motor, error, value};
    if (replace_when_first_is_done && status == ESC_FIRMWARE_UPDATE_STATUS_MOTOR_DONE) {
        replace_when_first_is_done = false;
        store_name(NUM_MOTORS - 1, "OTHER_BOARD_F421");
    }
}

static esc_identity_t reported[NUM_MOTORS];

void esc_firmware_update_send_esc(uint8_t motor, const esc_identity_t *esc) {
    reported[motor] = *esc;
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
    const uint8_t ack = WIRE_ACK;
    respond(esc, &ack, 1);
}

static bool packet_crc_ok(const sim_esc_t *esc) {
    size_t payload = esc->packet_length - 2;
    uint16_t crc = crc16(esc->packet, payload);
    return esc->packet[payload] == (uint8_t)crc && esc->packet[payload + 1] == (uint8_t)(crc >> 8);
}

static esc_fault_t active_fault(const sim_esc_t *esc) {
    return esc->lock_verified || esc->fault_from_start ? esc->fault : FAULT_NONE;
}

static bool power_fails(sim_esc_t *esc) {
    if (esc->steps_to_cut == 0) {
        esc->dead = true;
    } else if (esc->steps_to_cut != NEVER_CUT) {
        esc->steps_to_cut--;
    }
    return esc->dead;
}

/* Erases a page when a write starts at its beginning, then programs ascending
 * words, which can only clear bits. Losing power leaves the operation half done. */
static bool sim_write_flash(sim_esc_t *esc, size_t offset, const uint8_t *data, size_t length) {
    if (offset % FLASH_PAGE_SIZE == 0) {
        bool cut = power_fails(esc);
        memset(&esc->flash[offset], 0xFF, cut ? FLASH_PAGE_SIZE / 2u : FLASH_PAGE_SIZE);
        if (cut) {
            return false;
        }
    }
    for (size_t at = offset; at < offset + length; at += FLASH_WORD) {
        bool exact = at >= NAME_OFFSET || at < COARSE_STEP;
        bool cut = (exact || at % COARSE_STEP == 0) && power_fails(esc);
        for (size_t i = 0; i < (cut ? FLASH_WORD / 2u : FLASH_WORD); ++i) {
            esc->flash[at + i] &= data[at - offset + i];
        }
        if (cut) {
            return false;
        }
    }
    return memcmp(&esc->flash[offset], data, length) == 0;
}

/* Power returns: the bootloader starts from scratch. */
static void restore_power(sim_esc_t *esc) {
    esc->dead = false;
    esc->steps_to_cut = NEVER_CUT;
    esc->lose_ack_of_write = 0;
    esc->doubt_write = 0;
    esc->expect_payload = false;
    esc->buffer_length = 0;
    memset(esc->buffer, 0, sizeof(esc->buffer));
    esc->address = 0;
    esc->packet_length = 0;
    esc->framing_errors = 0;
    esc->response_length = 0;
    esc->running = false;
    esc->connected = false;
}

/* The bootloader's own checks before it starts the application. */
static bool can_start(const sim_esc_t *esc) {
    return esc->flash[TEST_IMAGE_SIZE] == AM32_START_ALLOWED;
}

/* BLHeli waits two bit times before every byte of a reply. */
static void blheli_respond(sim_esc_t *esc, const uint8_t *data, size_t length) {
    respond_after(esc, data, length, 2u * WIRE_BIT_TIME_US);
    esc->response_gap_us = 2u * WIRE_BIT_TIME_US;
}

static void blheli_reply(sim_esc_t *esc, uint8_t code) {
    blheli_respond(esc, &code, 1);
}

/* The chip resets if it touches an address without flash. */
static bool blheli_has_flash(const sim_esc_t *esc, uint32_t address) {
    return address < (esc->chip->image_size <= 0x1C00u ? 0x1C00u : BLHELI_FLASH_SIZE);
}

/* Losing power halves an erase and stops a write between two bytes. Every byte
 * counts where a jump or the layout tag is, and every 64th elsewhere. Nothing can
 * protect the erase of the first page or the entry, nor the middle of their jumps. */
static bool blheli_erase(sim_esc_t *esc) {
    size_t page = esc->address - esc->address % esc->chip->page_size;
    size_t size = esc->chip->page_size;
    bool cut = power_fails(esc);
    esc->unlucky = cut && (page == 0 || page == entry_page(esc->chip));
    memset(&esc->code[page], 0xFF, cut ? size / 2u : size);
    memset(&esc->written[page], 0, cut ? size / 2u : size);
    return !cut;
}

static bool blheli_program(sim_esc_t *esc) {
    /* The bootloader keeps one count for the buffer and the address. */
    for (size_t i = 0; i < esc->buffer_length; ++i) {
        size_t at = esc->address + i;
        assert(blheli_has_flash(esc, (uint32_t)at));
        assert(!esc->written[at]); /* a byte takes one write between erases */
        if ((i < 4 || i % 64 == 0) && power_fails(esc)) {
            esc->unlucky = at == 1 || at == entry_address(esc->chip) + 1u ||
                           at == entry_address(esc->chip) + 2u;
            return false;
        }
        esc->written[at] = true;
        esc->code[at] = esc->buffer[i];
    }
    return true;
}

static void blheli_payload(sim_esc_t *esc) {
    size_t wanted = (size_t)esc->buffer_length + 2;
    for (size_t i = 0; i < esc->packet_length && esc->received_length < wanted; ++i) {
        esc->received[esc->received_length++] = esc->packet[i];
    }
    if (esc->received_length < wanted) {
        return; /* waits for the rest without a time limit */
    }
    esc->expect_payload = false;
    memcpy(esc->packet, esc->received, wanted);
    esc->packet_length = wanted;
    bool intact = packet_crc_ok(esc);
    if (intact && esc->damage_payloads > 0) {
        esc->damage_payloads--;
        intact = false;
    }
    memcpy(esc->buffer, esc->received, esc->buffer_length);
    blheli_reply(esc, intact ? WIRE_ACK : WIRE_BAD_CRC);
}

static void blheli_packet(sim_esc_t *esc) {
    static const uint8_t restart[4] = {0};
    const uint8_t *packet = esc->packet;
    if (esc->dead || esc->framing_errors > 0) {
        return;
    }
    if (esc->expect_payload) {
        blheli_payload(esc);
        return;
    }
    if (esc->connected && memcmp(packet, restart, sizeof(restart)) == 0) {
        esc->connected = false;
    }
    if (!esc->connected) {
        const char hello[] = "BLHeli\xF4\x7D";
        size_t length = sizeof(hello) - 1;
        if (esc->packet_length >= length &&
            memcmp(&packet[esc->packet_length - length], hello, length) == 0) {
            const uint8_t info[WIRE_DEVICE_INFO_SIZE] = {
                '4', '7',  '1',
                'd', 0xE8, esc->signature ? esc->signature : esc->chip->signature,
                6,   1,    WIRE_ACK,
            };
            esc->connected = true;
            blheli_respond(esc, info, sizeof(info));
        }
        return;
    }
    if (esc->packet_length < 4 || !packet_crc_ok(esc)) {
        blheli_reply(esc, WIRE_BAD_CRC);
        return;
    }
    switch (packet[0]) {
    case WIRE_COMMAND_SET_ADDRESS:
        esc->address = (uint16_t)((packet[2] << 8) | packet[3]);
        esc->buffer_length = esc->address;
        blheli_reply(esc, WIRE_ACK);
        break;
    case WIRE_COMMAND_SET_BUFFER:
        esc->buffer_length = (uint16_t)((packet[2] << 8) | packet[3]);
        assert(esc->buffer_length <= WIRE_CHUNK_SIZE);
        esc->expect_payload = true;
        esc->received_length = 0;
        break;
    case WIRE_COMMAND_ERASE_FLASH:
        assert(esc->address < esc->chip->bootloader);
        if (blheli_erase(esc)) {
            blheli_reply(esc, WIRE_ACK);
        }
        break;
    case WIRE_COMMAND_PROGRAM_FLASH:
        assert(esc->address < esc->chip->bootloader);
        esc->writes++;
        if (blheli_program(esc) && esc->writes != esc->lose_ack_of_write) {
            blheli_reply(esc, WIRE_ACK);
        }
        break;
    case WIRE_COMMAND_READ_FLASH: {
        size_t length = packet[1] == 0 ? WIRE_CHUNK_SIZE : packet[1];
        uint8_t response[WIRE_CHUNK_SIZE + 3];
        for (size_t i = 0; i < length; ++i) {
            assert(blheli_has_flash(esc, (uint32_t)(esc->address + i)));
            response[i] = esc->code[esc->address + i];
        }
        append_crc(response, length);
        if (esc->unreadable != 0 && esc->address == esc->unreadable) {
            response[length] ^= 0xFFu;
        }
        response[length + 2] = WIRE_ACK;
        blheli_respond(esc, response, length + 3);
        break;
    }
    case WIRE_COMMAND_RUN:
        esc->running = packet[1] != 0;
        esc->connected = false;
        break;
    default:
        assert(!"unexpected bootloader command");
    }
}

static void process_packet(sim_esc_t *esc) {
    const esc_fault_t fault = active_fault(esc);
    const uint8_t *packet = esc->packet;
    if (esc->kind == ESC_BLHELI) {
        blheli_packet(esc);
        return;
    }
    if (esc->dead || esc->framing_errors > 0 || esc->packet_length < 4) {
        return;
    }
    if (esc->expect_payload) {
        /* Nothing else is understood until the payload arrives intact. */
        bool intact = esc->packet_length == (size_t)esc->buffer_length + 2 && packet_crc_ok(esc);
        if (intact && esc->damage_payloads > 0) {
            esc->damage_payloads--;
            intact = false;
        }
        if (!intact) {
            const uint8_t bad_crc = WIRE_BAD_CRC;
            respond(esc, &bad_crc, 1);
            return;
        }
        memcpy(esc->buffer, packet, esc->buffer_length);
        esc->expect_payload = false;
        const uint8_t ack = WIRE_ACK;
        respond_after(esc, &ack, 1, payload_reply_us);
        if (payload_reply_us != TURNAROUND_US) {
            raise_interrupt(now_us);
        }
        return;
    }
    if (esc->packet_length == 17 && packet[8] == 13 && packet[9] == 66 && packet[16] == 0x7D) {
        uint8_t info[WIRE_DEVICE_INFO_SIZE] = {
            '4', '7', '1', 0x14, TEST_LAYOUT, 0, 0, 1, WIRE_ACK,
        };
        if (esc->kind == ESC_WRONG_TARGET) {
            info[4] = 0x2B;
        }
        respond(esc, info, sizeof(info));
        return;
    }
    if (fault == FAULT_SILENT) {
        return;
    }
    if (!packet_crc_ok(esc)) {
        const uint8_t bad_crc = WIRE_BAD_CRC;
        respond(esc, &bad_crc, 1);
        return;
    }
    switch (packet[0]) {
    case WIRE_COMMAND_SET_ADDRESS:
        esc->address = (uint16_t)((packet[2] << 8) | packet[3]);
        respond_ack(esc);
        break;
    case WIRE_COMMAND_SET_BUFFER:
        esc->buffer_length = packet[2] == 1 ? WIRE_CHUNK_SIZE : packet[3];
        esc->expect_payload = true;
        break;
    case WIRE_COMMAND_PROGRAM_FLASH: {
        size_t offset = (size_t)esc->address - 0x1000u;
        assert(offset + esc->buffer_length <= FLASH_SIZE);
        if (fault == FAULT_NAK_PROGRAM) {
            const uint8_t bad_command = 0xC2u;
            respond(esc, &bad_command, 1);
            break;
        }
        if (offset == TEST_IMAGE_SIZE) {
            esc->buffer[AM32_SETTINGS_BOOTLOADER_VERSION] = BOOTLOADER_VERSION;
        }
        esc->writes++;
        if (!sim_write_flash(esc, offset, esc->buffer, esc->buffer_length)) {
            const uint8_t bad_ack = 0xC1u;
            if (!esc->dead) {
                respond(esc, &bad_ack, 1);
            }
            break;
        }
        if (fault == FAULT_CORRUPT_WRITE) {
            esc->flash[offset + 5] ^= 0x01u;
        }
        const uint8_t ack = WIRE_ACK;
        if (esc->writes != esc->lose_ack_of_write) {
            respond_after(esc, &ack, 1, program_reply_us);
        }
        break;
    }
    case WIRE_COMMAND_READ_FLASH: {
        size_t length = packet[1] == 0 ? WIRE_CHUNK_SIZE : packet[1];
        size_t offset = (size_t)esc->address - 0x1000u;
        uint8_t response[WIRE_CHUNK_SIZE + 3];
        memcpy(response, &esc->flash[offset], length);
        append_crc(response, length);
        if (esc->refuse_reads || (esc->doubt_write != 0 && esc->writes == esc->doubt_write)) {
            esc->doubt_write = 0;
            response[length] ^= 0xFFu;
        }
        response[length + 2] = WIRE_ACK;
        respond(esc, response, fault == FAULT_SHORT_READ && length > 100 ? 100 : length + 3);
        if (fault == FAULT_SLOW_READ) {
            esc->response_gap_us = SLOW_READ_GAP_US;
        }
        if (fault == FAULT_READ_FRAMING_ONCE && !esc->fault_used) {
            esc->fault_used = true;
            esc->response_bad_stop_byte = 3;
        }
        if (offset == TEST_IMAGE_SIZE && esc->flash[offset] == AM32_START_LOCKED) {
            esc->lock_verified = true;
        }
        break;
    }
    case WIRE_COMMAND_RUN:
        esc->running = can_start(esc);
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
           at < esc->response_start + esc->response_length * reply_byte_period(esc) -
                    esc->response_gap_us;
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
    uint32_t slot = (uint32_t)within / WIRE_BIT_TIME_US;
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
            esc->frame_start + WIRE_HALF_BIT_TIME_US + (uint64_t)esc->rx_slot * WIRE_BIT_TIME_US;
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
                esc->last_stop_end = esc->frame_start + 10u * WIRE_BIT_TIME_US;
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
    const esc_fault_t fault = active_fault(esc);
    process_packet(esc);
    if (!handshake && fault == FAULT_BAD_STOP_BIT) {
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
    now_us += skip_empty_slots && esc->kind == ESC_ABSENT ? WIRE_BIT_TIME_US : io_cost_us;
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
static bool chosen_by_hand;
static uint8_t motor_mask;

/* Settings of an ESC that has run before. */
static uint8_t stored_setting(size_t index) {
    return index == AM32_SETTINGS_START                ? AM32_START_ALLOWED
           : index == AM32_SETTINGS_BOOTLOADER_VERSION ? BOOTLOADER_VERSION
           : index < 192                               ? (uint8_t)(index * 5u + 7u)
                                                       : 0xFFu;
}

static bool settings_kept(const sim_esc_t *esc) {
    for (size_t i = 0; i < AM32_SETTINGS_SIZE; ++i) {
        if (esc->flash[TEST_IMAGE_SIZE + i] != stored_setting(i)) {
            return false;
        }
    }
    return true;
}

static void reset_bench(const esc_kind_t kinds[NUM_MOTORS]) {
    memset(escs, 0, sizeof(escs));
    memset(pin_output, 0, sizeof(pin_output));
    chosen_by_hand = false;
    motor_mask = 0xFF;
    memset(is_blheli, 0, sizeof(is_blheli));
    memset(scanned, 0, sizeof(scanned));
    memset(reported, 0, sizeof(reported));
    status_count = 0;
    warning_count = 0;
    skip_empty_slots = false;
    replace_when_first_is_done = false;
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
        escs[motor_pins[motor]].steps_to_cut = NEVER_CUT;
        store_name(motor, (const char *)&image[NAME_OFFSET]);
        for (size_t i = 0; i < AM32_SETTINGS_SIZE; ++i) {
            escs[motor_pins[motor]].flash[TEST_IMAGE_SIZE + i] = stored_setting(i);
        }
    }
}

static bool flash(esc_firmware_update_error_t *error, uint8_t *failed_motor, bool *modified) {
    const esc_job_t job = {
        .image = image,
        .image_size = TEST_IMAGE_SIZE,
        .engine = ESC_ENGINE_AM32,
        .chosen_by_hand = chosen_by_hand,
        .motor_mask = motor_mask,
    };
    return esc_bank_flash(&job, error, failed_motor, modified);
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
    assert(longest_masked_listen_us <= WIRE_START_POLL_SLICE_US + 5u);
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
    assert(escs[motor_pins[0]].writes == 0 && !escs[motor_pins[0]].running);
    assert(escs[motor_pins[7]].writes == 0);
    assert(first_status(ESC_FIRMWARE_UPDATE_STATUS_MOTOR_BEGIN) == status_count);
    assert(warning_count == 1);
    assert(strcmp(warnings[0], "ESC 8 bootloader is not supported; device info "
                               "34 37 31 14 2B 00 00 01 30") == 0);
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
        assert(escs[motor_pins[motor]].writes == TEST_IMAGE_SIZE / 256u + 2u);
        assert(settings_kept(&escs[motor_pins[motor]]) && escs[motor_pins[motor]].running);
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
    now_us = UINT32_MAX - (uint64_t)ESC_BOOTLOADER_ENTRY_MS * 1000u - 100u;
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
    for (uint32_t delay = 0; delay <= WIRE_START_POLL_SLICE_US + 10u; ++delay) {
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
        assert(warning_count == WIRE_PROGRAM_ATTEMPTS);
        for (unsigned attempt = 0; attempt < WIRE_PROGRAM_ATTEMPTS; ++attempt) {
            char expected[LOG_MAX_MESSAGE_SIZE + 1];
            (void)snprintf(expected, sizeof(expected), "ESC 3 address 1000 attempt %u/3: %s",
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
    /* The first long reply is the settings page, read before any write. */
    escs[motor_pins[0]].fault = FAULT_SHORT_READ;
    escs[motor_pins[0]].fault_from_start = true;
    esc_firmware_update_error_t error = ESC_FIRMWARE_UPDATE_ERROR_NONE;
    uint8_t failed_motor = UINT8_MAX;
    bool modified = false;

    assert(!flash(&error, &failed_motor, &modified));
    assert(error == ESC_FIRMWARE_UPDATE_ERROR_WRONG_BOARD && failed_motor == 0 && !modified);
    uint64_t short_reply_us = 100u * UART_BYTE_US;
    assert(longest_masked_listen_us >= short_reply_us);
    assert(longest_masked_listen_us <=
           short_reply_us + WIRE_INTER_BYTE_TIMEOUT_US + WIRE_START_POLL_SLICE_US);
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
    uint32_t nominal = (WIRE_CHUNK_SIZE + 3u) * WIRE_REPLY_BYTE_TIME_US;
    uint32_t budget = nominal + nominal / 16u + WIRE_INTER_BYTE_TIMEOUT_US;
    /* The last byte that may start is the one that still ends in budget. */
    unsigned cut_at = (budget - UART_BYTE_US) / (UART_BYTE_US + SLOW_READ_GAP_US) + 1u;
    char expected[LOG_MAX_MESSAGE_SIZE + 1];
    (void)snprintf(expected, sizeof(expected),
                   "ESC 1 address 1000 attempt 1/3: verify reply too slow (deadline) at byte %u",
                   cut_at);
    assert(warning_count == WIRE_PROGRAM_ATTEMPTS && strcmp(warnings[0], expected) == 0);
    assert(longest_masked_listen_us <= budget + WIRE_START_POLL_SLICE_US);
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
    assert(strcmp(warnings[0], "ESC 1 address 1000 attempt 1/3: verify framing error "
                               "(start/stop bit) at byte 3") == 0);
}

static const esc_kind_t full_bank[NUM_MOTORS] = {ESC_PRESENT, ESC_PRESENT, ESC_PRESENT,
                                                 ESC_PRESENT, ESC_PRESENT, ESC_PRESENT,
                                                 ESC_PRESENT, ESC_PRESENT};

/* Expects the bank to stop at ESC 5 without a single write to any ESC. */
static void assert_board_refused(const char *warning) {
    esc_firmware_update_error_t error = ESC_FIRMWARE_UPDATE_ERROR_NONE;
    uint8_t failed_motor = 0;
    bool modified = true;

    assert(!flash(&error, &failed_motor, &modified));
    assert(error == ESC_FIRMWARE_UPDATE_ERROR_WRONG_BOARD && failed_motor == 4 && !modified);
    assert(first_status(ESC_FIRMWARE_UPDATE_STATUS_MOTOR_BEGIN) == status_count);
    for (uint8_t motor = 0; motor < NUM_MOTORS; ++motor) {
        assert(escs[motor_pins[motor]].writes == 0 && !escs[motor_pins[motor]].running);
    }
    assert(warning_count == 1 && strcmp(warnings[0], warning) == 0);
    /* The caller starts the others when nothing was modified, but not this one. */
    esc_bank_run_all(failed_motor);
    for (uint8_t motor = 0; motor < NUM_MOTORS; ++motor) {
        assert(escs[motor_pins[motor]].running == (motor != 4));
    }
}

/* Boards with the same chip pass the handshake but need other pins or dead
 * time. */
static void test_another_board_stops_the_bank_before_any_write(void) {
    const char *names[] = {"OTHER_BOARD_F421", "TEST_BOARD_F42", "TEST_BOARD_F421X"};
    for (size_t n = 0; n < sizeof(names) / sizeof(names[0]); ++n) {
        char expected[LOG_MAX_MESSAGE_SIZE + 1];
        reset_bench(full_bank);
        store_name(4, names[n]);
        (void)snprintf(expected, sizeof(expected),
                       "ESC 5 is another board than the firmware is for: \"%s\"", names[n]);
        assert_board_refused(expected);
    }
}

/* An ESC without a name could be any board. */
static void test_esc_without_a_name_is_refused(void) {
    reset_bench(full_bank);
    memset(escs[motor_pins[4]].flash, 0xFF, FLASH_SIZE);
    assert_board_refused("ESC 5 did not say which board it is");

    reset_bench(full_bank);
    store_name(4, "");
    assert_board_refused("ESC 5 did not say which board it is");
}

static void test_lock_of_another_board_is_refused(void) {
    reset_bench(full_bank);
    sim_esc_t *esc = &escs[motor_pins[4]];
    esc->flash[TEST_IMAGE_SIZE] = AM32_START_LOCKED;
    memcpy(&esc->flash[TEST_IMAGE_SIZE + AM32_SETTINGS_LOCK_NAME], "OTHER_BOARD_F421", 17);
    assert_board_refused("ESC 5 is another board than the firmware is for: \"OTHER_BOARD_F421\"");
}

static void test_name_comparison_ignores_bytes_after_the_name(void) {
    reset_bench(full_bank);
    memset(&escs[motor_pins[4]].flash[NAME_OFFSET + strlen("TEST_BOARD_F421") + 1], 0xAB, 4);
    assert_full_bank_flashes();
}

static void test_unreadable_board_name_stops_the_bank(void) {
    reset_bench(full_bank);
    escs[motor_pins[4]].refuse_reads = true;
    assert_board_refused("ESC 5 did not say which board it is");

    reset_bench(full_bank);
    escs[motor_pins[4]].fault = FAULT_BAD_STOP_BIT;
    escs[motor_pins[4]].fault_from_start = true;
    assert_board_refused("ESC 5 did not say which board it is");
}

static void test_esc_without_settings_gets_defaults(void) {
    reset_bench(full_bank);
    sim_esc_t *esc = &escs[motor_pins[4]];
    memset(&esc->flash[TEST_IMAGE_SIZE], 0xFF, FLASH_PAGE_SIZE);
    esc_firmware_update_error_t error = ESC_FIRMWARE_UPDATE_ERROR_VERIFY;
    uint8_t failed_motor = 0;
    bool modified = false;

    assert(flash(&error, &failed_motor, &modified));
    /* The application replaces settings older than its own version. */
    assert(esc->running && esc->flash[TEST_IMAGE_SIZE + AM32_SETTINGS_VERSION] == 0);
}

/* The bank is checked first, but the last ESC waits minutes for its turn. */
static void test_esc_replaced_while_waiting_is_not_written(void) {
    reset_bench(full_bank);
    replace_when_first_is_done = true;
    esc_firmware_update_error_t error = ESC_FIRMWARE_UPDATE_ERROR_NONE;
    uint8_t failed_motor = 0;
    bool modified = false;

    assert(!flash(&error, &failed_motor, &modified));
    assert(error == ESC_FIRMWARE_UPDATE_ERROR_WRONG_BOARD && failed_motor == 7 && modified);
    assert(escs[motor_pins[7]].writes == 0);
}

/* The bootloader waits for a damaged payload to be sent again, and would take
 * any other command for it. */
static void test_damaged_payload_is_sent_again(void) {
    reset_bench(full_bank);
    escs[motor_pins[4]].damage_payloads = WIRE_PROGRAM_ATTEMPTS - 1u;
    assert_full_bank_flashes();
    assert(warning_count == 0);
}

/* A lost reply does not mean a lost write, so it is read back first. */
static void test_lost_program_reply_is_read_back(void) {
    for (unsigned write = 1; write <= TEST_IMAGE_SIZE / 256u + 2u; ++write) {
        reset_bench(full_bank);
        sim_esc_t *esc = &escs[motor_pins[4]];
        esc->lose_ack_of_write = write;
        esc_firmware_update_error_t error = ESC_FIRMWARE_UPDATE_ERROR_VERIFY;
        uint8_t failed_motor = 0;
        bool modified = false;
        assert(flash(&error, &failed_motor, &modified));
        assert(memcmp(esc->flash, image, TEST_IMAGE_SIZE) == 0 && settings_kept(esc));
        assert(esc->writes == TEST_IMAGE_SIZE / 256u + 2u && warning_count == 0);
    }
}

/* Either the settings the motor needs, or a reason for the application to load its
 * defaults: an old version, or a last setting that was never written. */
static bool settings_usable(const sim_esc_t *esc) {
    const uint8_t *settings = &esc->flash[TEST_IMAGE_SIZE];
    if (settings[AM32_SETTINGS_AUTO_ADVANCE] == 0xFFu) {
        return true;
    }
    for (size_t i = 0; i <= AM32_SETTINGS_AUTO_ADVANCE; ++i) {
        if (settings[i] != stored_setting(i)) {
            return settings[AM32_SETTINGS_VERSION] == 0;
        }
    }
    return true;
}

/* Cuts one ESC's power at every step of its flash. After power returns, it must
 * never start a mix of old and new firmware, and a plain retry must succeed,
 * without anything the Pico or Pi remembers. Returns the number of steps. */
static uint32_t cut_power_at_every_step(unsigned doubt_write) {
    const esc_kind_t kinds[NUM_MOTORS] = {ESC_PRESENT, ESC_ABSENT, ESC_ABSENT, ESC_ABSENT,
                                          ESC_ABSENT,  ESC_ABSENT, ESC_ABSENT, ESC_ABSENT};
    static uint8_t old_firmware[TEST_IMAGE_SIZE];
    for (uint32_t cut = 0;; ++cut) {
        reset_bench(kinds);
        skip_empty_slots = true;
        sim_esc_t *esc = &escs[motor_pins[0]];
        memset(esc->flash, 0x11, NAME_OFFSET);
        memcpy(old_firmware, esc->flash, TEST_IMAGE_SIZE);
        esc->steps_to_cut = cut;
        esc->doubt_write = doubt_write;
        esc_firmware_update_error_t error = ESC_FIRMWARE_UPDATE_ERROR_NONE;
        uint8_t failed_motor = 0;
        bool modified = false;
        bool flashed = flash(&error, &failed_motor, &modified);
        if (!esc->dead) {
            assert(flashed && settings_kept(esc));
            return cut;
        }
        assert(!flashed && failed_motor == 0 && modified);
        assert(!can_start(esc) || memcmp(esc->flash, old_firmware, TEST_IMAGE_SIZE) == 0 ||
               memcmp(esc->flash, image, TEST_IMAGE_SIZE) == 0);
        assert(!can_start(esc) || settings_usable(esc));

        restore_power(esc);
        status_count = 0;
        warning_count = 0;
        assert(flash(&error, &failed_motor, &modified));
        assert(memcmp(esc->flash, image, TEST_IMAGE_SIZE) == 0 && esc->running);
        assert(settings_usable(esc));
    }
}

static void test_power_cut_at_any_step_is_recoverable(void) {
    uint32_t steps = cut_power_at_every_step(0);
    /* Every word of both settings writes, after an erase each. */
    assert(steps > 2u * (1u + AM32_SETTINGS_SIZE / FLASH_WORD));
    /* Also while the lock, the page with the name, or the unlock is repeated. */
    const unsigned repeated[] = {1, 2 + FLASH_PAGE_SIZE / 256u, 2 + TEST_IMAGE_SIZE / 256u};
    for (size_t i = 0; i < sizeof(repeated) / sizeof(repeated[0]); ++i) {
        assert(cut_power_at_every_step(repeated[i]) > steps);
    }
}

/* Once the name in the application is erased, only the lock still holds it. A
 * second power cut, early in the retry, must not lose that one too. */
static void test_second_power_cut_is_recoverable(void) {
    const esc_kind_t kinds[NUM_MOTORS] = {ESC_PRESENT, ESC_ABSENT, ESC_ABSENT, ESC_ABSENT,
                                          ESC_ABSENT,  ESC_ABSENT, ESC_ABSENT, ESC_ABSENT};
    sim_esc_t *esc = &escs[motor_pins[0]];
    esc_firmware_update_error_t error = ESC_FIRMWARE_UPDATE_ERROR_NONE;
    uint8_t failed_motor = 0;
    bool modified = false;
    uint32_t first_cut = 0;
    do {
        reset_bench(kinds);
        skip_empty_slots = true;
        esc->steps_to_cut = first_cut++;
        assert(!flash(&error, &failed_motor, &modified));
    } while (esc->flash[NAME_OFFSET] != 0xFF);

    static sim_esc_t interrupted;
    interrupted = *esc;
    for (uint32_t second_cut = 0; second_cut < 2u * AM32_SETTINGS_SIZE / FLASH_WORD; ++second_cut) {
        *esc = interrupted;
        restore_power(esc);
        esc->steps_to_cut = second_cut;
        status_count = 0;
        warning_count = 0;
        (void)flash(&error, &failed_motor, &modified);
        restore_power(esc);
        status_count = 0;
        warning_count = 0;
        assert(flash(&error, &failed_motor, &modified));
        assert(memcmp(esc->flash, image, TEST_IMAGE_SIZE) == 0 && esc->running);
    }
}

static const bluejay_chip_t *const bb21 = &chips[0];
static const bluejay_chip_t *const bb51 = &chips[1];
static uint8_t blheli_image[0x3200];
static uint8_t blheli_old[0x3200];

/* An application like the real ones: address 0 jumps to the end of the code, and
 * from there to the program. No other byte is a jump or does nothing. */
static void make_blheli_image(uint8_t *out, const bluejay_chip_t *chip, uint8_t fill,
                              const char *tag) {
    for (size_t i = 0; i < chip->image_size; ++i) {
        out[i] = (uint8_t)(0x40u + (i * 7u + fill) % 0x40u);
    }
    size_t settings = settings_address(chip);
    make_jump(entry_address(chip), out);
    memset(&out[entry_page(chip)], 0xFF, chip->page_size);
    const uint8_t program[] = {BLUEJAY_LJMP, 0x0A, fill};
    memcpy(&out[entry_address(chip)], program, sizeof(program));
    out[settings + 0x0Du] = 0x55;
    out[settings + 0x0Eu] = 0xAA;
    memset(&out[settings + 0x90u], 0xFF, 0x200u - 0x90u);
    memset(&out[settings + 0x40u], ' ', BLUEJAY_TAG_SIZE);
    memcpy(&out[settings + 0x40u], tag, strlen(tag));
}

/* Turns an ESC into one that has run the old firmware with the given layout tag. */
static sim_esc_t *fit_blheli(uint8_t motor, const bluejay_chip_t *chip, const char *tag) {
    sim_esc_t *esc = &escs[motor_pins[motor]];
    esc->kind = ESC_BLHELI;
    esc->chip = chip;
    make_blheli_image(blheli_old, chip, 0x11, tag);
    /* Older firmware can fill the page of its entry with code. */
    memset(&blheli_old[entry_page(chip)], 0x55, chip->page_size - BLUEJAY_JUMP_SIZE);
    memset(esc->code, 0xFF, sizeof(esc->code));
    memcpy(esc->code, blheli_old, chip->image_size);
    memset(esc->written, 1, chip->image_size);
    return esc;
}

typedef enum { STARTS_BOOTLOADER, STARTS_OLD, STARTS_NEW, STARTS_BROKEN } blheli_start_t;

/* An application replaces settings without a signature by its defaults, but would use
 * whatever else is in settings that have one. */
static bool blheli_settings_usable(const sim_esc_t *esc, const uint8_t *firmware) {
    size_t settings = settings_address(esc->chip);
    const uint8_t signature[] = {0x55, 0xAA};
    return memcmp(&esc->code[settings + 0x0D], signature, sizeof(signature)) != 0 ||
           memcmp(&esc->code[settings], &firmware[settings], BLUEJAY_SETTINGS_SIZE) == 0;
}

/* Follows the instructions the chip runs when it gets power. */
static blheli_start_t blheli_start(const sim_esc_t *esc) {
    uint32_t at = 0;
    for (unsigned steps = 0; steps < 0x10000u; ++steps) {
        if (at == esc->chip->bootloader) {
            return STARTS_BOOTLOADER;
        }
        if (!blheli_has_flash(esc, at)) {
            return STARTS_BROKEN;
        }
        if (esc->code[at] == BLUEJAY_ERASED) {
            at++;
        } else if (esc->code[at] == BLUEJAY_LJMP) {
            at = ((uint32_t)esc->code[at + 1] << 8) | esc->code[at + 2];
        } else {
            break;
        }
    }
    size_t size = settings_address(esc->chip);
    if (memcmp(esc->code, blheli_image, size) == 0) {
        return blheli_settings_usable(esc, blheli_image) ? STARTS_NEW : STARTS_BROKEN;
    }
    bool old = memcmp(esc->code, blheli_old, size) == 0;
    return old && blheli_settings_usable(esc, blheli_old) ? STARTS_OLD : STARTS_BROKEN;
}

static bool blheli_done(const sim_esc_t *esc) {
    return blheli_start(esc) == STARTS_NEW &&
           memcmp(esc->code, blheli_image, esc->chip->image_size) == 0;
}

/* The user looks at the ESC, and names the board if it does not. */
static void see_blheli(uint8_t motor) {
    identify(motor, &scanned[motor]);
    chosen_by_hand = scanned[motor].state == ESC_STATE_UNNAMED;
}

static bool flash_blheli(const bluejay_chip_t *chip, uint8_t motors,
                         esc_firmware_update_error_t *error, bool *modified) {
    const esc_job_t job = {
        .image = blheli_image,
        .image_size = chip->image_size,
        .engine = ESC_ENGINE_BLUEJAY,
        .chosen_by_hand = chosen_by_hand,
        .motor_mask = motors,
    };
    uint8_t failed_motor = 0;
    return esc_bank_flash(&job, error, &failed_motor, modified);
}

static void test_flashes_bluejay_on_both_chips(void) {
    const bluejay_chip_t *const both[] = {bb21, bb51};
    for (size_t c = 0; c < 2; ++c) {
        reset_bench(full_bank);
        make_blheli_image(blheli_image, both[c], 0x22, "#T_H_05#");
        sim_esc_t *esc = fit_blheli(2, both[c], "#T_H_05#");
        assert(blheli_start(esc) == STARTS_OLD);
        esc_firmware_update_error_t error = ESC_FIRMWARE_UPDATE_ERROR_VERIFY;
        bool modified = false;
        assert(flash_blheli(both[c], 1u << 2, &error, &modified));
        assert(error == ESC_FIRMWARE_UPDATE_ERROR_NONE && modified && warning_count == 0);
        assert(blheli_done(esc) && esc->running && esc->collisions == 0);
        /* The unselected AM32 ESCs are started again, but never written. */
        assert(count_status(ESC_FIRMWARE_UPDATE_STATUS_MOTOR_DONE, 2) == 1);
        for (uint8_t motor = 0; motor < NUM_MOTORS; ++motor) {
            assert(motor == 2 ||
                   (escs[motor_pins[motor]].writes == 0 && escs[motor_pins[motor]].running));
        }
    }
}

static void assert_blheli_refused(esc_firmware_update_error_t wanted) {
    esc_firmware_update_error_t error = ESC_FIRMWARE_UPDATE_ERROR_NONE;
    bool modified = true;
    assert(!flash_blheli(bb21, 1u << 0, &error, &modified));
    assert(error == wanted && !modified && escs[motor_pins[0]].writes == 0);
}

static void test_bluejay_never_goes_on_another_esc(void) {
    make_blheli_image(blheli_image, bb21, 0x22, "#T_H_05#");
    reset_bench(full_bank);
    assert_blheli_refused(ESC_FIRMWARE_UPDATE_ERROR_WRONG_TARGET); /* AM32 */
    reset_bench(full_bank);
    (void)fit_blheli(0, bb51, "#T_H_05#");
    assert_blheli_refused(ESC_FIRMWARE_UPDATE_ERROR_WRONG_TARGET); /* larger chip */
    const char *tags[] = {"#T_H_10#", "#S_H_05#", "T_H_05", ""};
    for (size_t t = 0; t < sizeof(tags) / sizeof(tags[0]); ++t) {
        reset_bench(full_bank);
        (void)fit_blheli(0, bb21, tags[t]);
        assert_blheli_refused(ESC_FIRMWARE_UPDATE_ERROR_WRONG_BOARD);
    }
}

static void test_am32_never_goes_on_a_blheli_esc(void) {
    reset_bench(full_bank);
    (void)fit_blheli(0, bb21, "#T_H_05#");
    chosen_by_hand = true;
    esc_firmware_update_error_t error = ESC_FIRMWARE_UPDATE_ERROR_NONE;
    uint8_t failed_motor = 0;
    bool modified = true;
    assert(!flash(&error, &failed_motor, &modified));
    assert(error == ESC_FIRMWARE_UPDATE_ERROR_WRONG_TARGET && failed_motor == 0 && !modified);
}

/* Other firmware could start in a way that the jumps to the bootloader miss, and an
 * image that is laid out differently could not be held back. */
static void test_bluejay_needs_a_way_back(void) {
    make_blheli_image(blheli_image, bb21, 0x22, "#T_H_05#");
    reset_bench(full_bank);
    fit_blheli(0, bb21, "#T_H_05#")->code[1] = 0x10;
    assert_blheli_refused(ESC_FIRMWARE_UPDATE_ERROR_WRONG_TARGET);

    reset_bench(full_bank);
    (void)fit_blheli(0, bb21, "#T_H_05#");
    blheli_image[entry_page(bb21)] = 0x55;
    assert_blheli_refused(ESC_FIRMWARE_UPDATE_ERROR_WRONG_TARGET);
}

static void test_bluejay_recovers_from_line_errors(void) {
    make_blheli_image(blheli_image, bb21, 0x22, "#T_H_05#");
    for (unsigned write = 1; write <= 32; ++write) {
        reset_bench(full_bank);
        sim_esc_t *esc = fit_blheli(0, bb21, "#T_H_05#");
        esc->lose_ack_of_write = write;
        esc->damage_payloads = write == 1 ? 2 : 0;
        esc_firmware_update_error_t error = ESC_FIRMWARE_UPDATE_ERROR_VERIFY;
        bool modified = false;
        assert(flash_blheli(bb21, 1u << 0, &error, &modified));
        /* A lost reply is read back, and only a damaged payload is sent again. */
        assert(warning_count == esc->damage_payloads + (write == 1 ? 2u : 0u));
        assert(blheli_done(esc));
    }
}

/* The first and last steps are all different. The pages between them are alike. */
static uint32_t next_cut(uint32_t cut, uint32_t steps) {
    return cut < 20 || cut + 25 > steps ? cut + 1 : cut + 7;
}

/* Cuts power throughout a flash that starts from `from`. The chip must always return
 * to its bootloader or run complete firmware, and a retry must succeed. Counts the
 * moments nothing can protect. */
static void cut_blheli_throughout(const bluejay_chip_t *chip, const sim_esc_t *from, uint32_t steps,
                                  unsigned *unlucky) {
    for (uint32_t cut = 0;; cut = next_cut(cut, steps)) {
        esc_firmware_update_error_t error = ESC_FIRMWARE_UPDATE_ERROR_NONE;
        bool modified = false;
        reset_bench(full_bank);
        sim_esc_t *esc = &escs[motor_pins[0]];
        *esc = *from;
        restore_power(esc);
        esc->steps_to_cut = cut;
        see_blheli(0);
        bool flashed = flash_blheli(chip, 1u << 0, &error, &modified);
        if (!esc->dead) {
            assert(flashed && blheli_done(esc));
            return;
        }
        assert(!flashed && modified);
        if (blheli_start(esc) == STARTS_BROKEN) {
            assert(esc->unlucky);
            (*unlucky)++;
            continue;
        }
        restore_power(esc);
        status_count = 0;
        warning_count = 0;
        /* The board name is only gone while the settings page is replaced. */
        see_blheli(0);
        assert(flash_blheli(chip, 1u << 0, &error, &modified));
        assert(blheli_done(esc));
    }
}

static uint32_t count_blheli_steps(const bluejay_chip_t *chip) {
    esc_firmware_update_error_t error = ESC_FIRMWARE_UPDATE_ERROR_NONE;
    bool modified = false;
    reset_bench(full_bank);
    sim_esc_t *esc = fit_blheli(0, chip, "#T_H_05#");
    esc->steps_to_cut = NEVER_CUT - 1u;
    assert(flash_blheli(chip, 1u << 0, &error, &modified));
    return NEVER_CUT - 1u - esc->steps_to_cut;
}

static void test_bluejay_survives_power_cuts(void) {
    static sim_esc_t from;
    const bluejay_chip_t *const both[] = {bb21, bb51};
    for (size_t c = 0; c < 2; ++c) {
        make_blheli_image(blheli_image, both[c], 0x22, "#T_H_05#");
        uint32_t steps = count_blheli_steps(both[c]);
        reset_bench(full_bank);
        from = *fit_blheli(0, both[c], "#T_H_05#");
        unsigned unlucky = 0;
        cut_blheli_throughout(both[c], &from, steps, &unlucky);
        /* Two erases, and the middle of two jumps. */
        assert(unlucky == 5);
    }
}

/* The retry can also bring another image, when the user corrects a wrong choice. */
static void test_bluejay_survives_a_second_power_cut(void) {
    static sim_esc_t interrupted;
    const bluejay_chip_t *const both[] = {bb21, bb51};
    for (size_t c = 0; c < 2; ++c) {
        const bluejay_chip_t *chip = both[c];
        make_blheli_image(blheli_image, chip, 0x22, "#T_H_05#");
        uint32_t steps = count_blheli_steps(chip);
        const uint32_t first_cuts[] = {0, 3, 7, 9, 13, 16, 60, steps - 20, steps - 16, steps - 1};
        for (size_t f = 0; f < sizeof(first_cuts) / sizeof(first_cuts[0]); ++f) {
            esc_firmware_update_error_t error = ESC_FIRMWARE_UPDATE_ERROR_NONE;
            bool modified = false;
            unsigned unlucky = 0;
            make_blheli_image(blheli_image, chip, 0x22, "#T_H_05#");
            reset_bench(full_bank);
            sim_esc_t *esc = fit_blheli(0, chip, "#T_H_05#");
            esc->steps_to_cut = first_cuts[f];
            assert(!flash_blheli(chip, 1u << 0, &error, &modified) && esc->dead);
            if (esc->unlucky) {
                continue;
            }
            interrupted = *esc;
            if (f % 2 == 1) {
                /* What runs until the new image is complete is the first one. */
                if (blheli_start(esc) == STARTS_NEW) {
                    memcpy(blheli_old, blheli_image, chip->image_size);
                }
                make_blheli_image(blheli_image, chip, 0x33, "#T_H_05#");
            }
            cut_blheli_throughout(chip, &interrupted, steps, &unlucky);
            assert(unlucky <= 5);
        }
    }
}

/* A jump that cannot be read may be the only way back to the bootloader. */
static void test_unreadable_jump_is_never_erased(void) {
    make_blheli_image(blheli_image, bb21, 0x22, "#T_H_05#");
    reset_bench(full_bank);
    sim_esc_t *esc = fit_blheli(0, bb21, "#T_H_05#");
    uint8_t jump[BLUEJAY_JUMP_SIZE];
    make_jump(bb21->bootloader, jump);
    memcpy(&esc->code[bb21->page_size], jump, sizeof(jump));
    esc->unreadable = bb21->page_size;
    esc_firmware_update_error_t error = ESC_FIRMWARE_UPDATE_ERROR_NONE;
    bool modified = false;
    assert(!flash_blheli(bb21, 1u << 0, &error, &modified));
    assert(error == ESC_FIRMWARE_UPDATE_ERROR_VERIFY);
    assert(memcmp(&esc->code[bb21->page_size], jump, sizeof(jump)) == 0);
    esc->unreadable = 0;
    assert(flash_blheli(bb21, 1u << 0, &error, &modified) && blheli_done(esc));
}

/* An older chip that we have no firmware for still has to return to its own. */
static void test_unsupported_blheli_esc_is_started_again(void) {
    reset_bench(full_bank);
    sim_esc_t *esc = fit_blheli(0, bb21, "#A_L_05#");
    esc->signature = 0xB1;
    esc_bank_scan();
    assert(reported[0].state == ESC_STATE_UNSUPPORTED);
    esc_bank_run_all(UINT8_MAX);
    assert(esc->running && esc->writes == 0);
}

static void test_scan_reports_every_esc(void) {
    const esc_kind_t kinds[NUM_MOTORS] = {ESC_PRESENT, ESC_PRESENT, ESC_PRESENT, ESC_PRESENT,
                                          ESC_PRESENT, ESC_ABSENT,  ESC_PRESENT, ESC_WRONG_TARGET};
    reset_bench(kinds);
    store_name(1, "OTHER_BOARD_F421");
    store_name(2, "");
    sim_esc_t *locked = &escs[motor_pins[3]];
    store_name(3, "");
    locked->flash[TEST_IMAGE_SIZE] = AM32_START_LOCKED;
    memcpy(&locked->flash[TEST_IMAGE_SIZE + AM32_SETTINGS_LOCK_NAME], "TEST_BOARD_F421", 16);
    (void)fit_blheli(4, bb21, "#A_H_05#");
    (void)fit_blheli(6, bb51, "");

    esc_bank_scan();
    const esc_identity_t wanted[NUM_MOTORS] = {
        {ESC_STATE_IDENTIFIED, ESC_ENGINE_AM32, TEST_LAYOUT, false, "TEST_BOARD_F421"},
        {ESC_STATE_IDENTIFIED, ESC_ENGINE_AM32, TEST_LAYOUT, false, "OTHER_BOARD_F421"},
        {ESC_STATE_UNNAMED, ESC_ENGINE_AM32, TEST_LAYOUT, false, ""},
        {ESC_STATE_IDENTIFIED, ESC_ENGINE_AM32, TEST_LAYOUT, true, "TEST_BOARD_F421"},
        {ESC_STATE_IDENTIFIED, ESC_ENGINE_BLUEJAY, 0xB2, false, "A_H_05"},
        {ESC_STATE_ABSENT, ESC_ENGINE_NONE, 0, false, ""},
        {ESC_STATE_UNNAMED, ESC_ENGINE_BLUEJAY, 0xB5, false, ""},
        {ESC_STATE_UNSUPPORTED, ESC_ENGINE_NONE, 0, false, ""},
    };
    for (uint8_t motor = 0; motor < NUM_MOTORS; ++motor) {
        const esc_identity_t *got = &reported[motor];
        assert(got->state == wanted[motor].state && got->engine == wanted[motor].engine);
        assert(got->chip == wanted[motor].chip && got->interrupted == wanted[motor].interrupted);
        assert(strcmp(got->name, wanted[motor].name) == 0);
        assert(escs[motor_pins[motor]].writes == 0);
    }
    /* Each kind needs its own command to start its application. */
    esc_bank_run_all(UINT8_MAX);
    assert(escs[motor_pins[0]].running && escs[motor_pins[4]].running);
}

/* A board that cannot name itself, or that a wrong choice gave another name. */
static void test_board_chosen_by_hand_is_flashed(void) {
    const char *names[] = {"", "OTHER_BOARD_F421"};
    for (size_t n = 0; n < 2; ++n) {
        reset_bench(full_bank);
        store_name(4, names[n]);
        esc_bank_scan();
        chosen_by_hand = true;
        motor_mask = 1u << 4;
        esc_firmware_update_error_t error = ESC_FIRMWARE_UPDATE_ERROR_VERIFY;
        uint8_t failed_motor = 0;
        bool modified = false;
        assert(flash(&error, &failed_motor, &modified));
        const sim_esc_t *esc = &escs[motor_pins[4]];
        assert(memcmp(esc->flash, image, TEST_IMAGE_SIZE) == 0 && settings_kept(esc));
        for (uint8_t motor = 0; motor < NUM_MOTORS; ++motor) {
            assert(escs[motor_pins[motor]].running);
            assert(motor == 4 || escs[motor_pins[motor]].writes == 0);
        }
    }
}

/* The user chose for the ESC they saw, not for one that takes its place. */
static void test_choice_does_not_carry_over_to_another_esc(void) {
    const char *names[][2] = {{"", "OTHER_BOARD_F421"},
                              {"OTHER_BOARD_F421", ""},
                              {"OTHER_BOARD_F421", "THIRD_BOARD_F421"}};
    for (size_t n = 0; n < 3; ++n) {
        reset_bench(full_bank);
        store_name(4, names[n][0]);
        esc_bank_scan();
        store_name(4, names[n][1]);
        chosen_by_hand = true;
        motor_mask = 1u << 4;
        esc_firmware_update_error_t error = ESC_FIRMWARE_UPDATE_ERROR_NONE;
        uint8_t failed_motor = 0;
        bool modified = true;
        assert(!flash(&error, &failed_motor, &modified) && !modified);
        assert(error == ESC_FIRMWARE_UPDATE_ERROR_WRONG_BOARD);
        assert(escs[motor_pins[4]].writes == 0);
    }
}

/* An image size names one flash layout, so it can't reach a chip of another size. */
static void test_am32_image_sizes_match_the_chips(void) {
    const struct {
        uint8_t code;
        uint16_t size;
    } known[] = {{0x1F, 27648}, {0x35, 59392}, {0x15, 40960}};
    for (size_t chip = 0; chip < 3; ++chip) {
        for (size_t size = 0; size < 3; ++size) {
            const esc_identity_t esc = {.chip = known[chip].code};
            assert(am32_fits(&esc, known[size].size) == (chip == size));
        }
    }
}

int main(void) {
    for (size_t i = 0; i < TEST_IMAGE_SIZE; ++i) {
        image[i] = (uint8_t)(i * 7u + 3u);
    }
    memset(&image[NAME_OFFSET], 0, AM32_BOARD_NAME_SIZE);
    memcpy(&image[NAME_OFFSET], "TEST_BOARD_F421", strlen("TEST_BOARD_F421"));
    test_flashes_only_the_escs_that_answer();
    test_fails_without_writing_when_no_esc_answers();
    test_wrong_target_stops_the_bank_before_any_write();
    test_another_board_stops_the_bank_before_any_write();
    test_name_comparison_ignores_bytes_after_the_name();
    test_unreadable_board_name_stops_the_bank();
    test_esc_without_a_name_is_refused();
    test_lock_of_another_board_is_refused();
    test_esc_without_settings_gets_defaults();
    test_esc_replaced_while_waiting_is_not_written();
    test_damaged_payload_is_sent_again();
    test_lost_program_reply_is_read_back();
    test_power_cut_at_any_step_is_recoverable();
    test_second_power_cut_is_recoverable();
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
    test_scan_reports_every_esc();
    test_board_chosen_by_hand_is_flashed();
    test_choice_does_not_carry_over_to_another_esc();
    test_am32_image_sizes_match_the_chips();
    test_flashes_bluejay_on_both_chips();
    test_bluejay_never_goes_on_another_esc();
    test_am32_never_goes_on_a_blheli_esc();
    test_bluejay_needs_a_way_back();
    test_bluejay_recovers_from_line_errors();
    test_bluejay_survives_power_cuts();
    test_bluejay_survives_a_second_power_cut();
    test_unsupported_blheli_esc_is_started_again();
    test_unreadable_jump_is_never_erased();
    puts("ESC bootloader tests passed");
    return 0;
}
#endif
