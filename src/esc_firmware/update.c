#include "update.h"
#include "usb_comm.h"
#include "usb_tx.h"
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

static uint8_t image_buffer[ESC_FIRMWARE_MAX_IMAGE_SIZE];
static uint8_t target;
static uint8_t motor_mask;
static uint16_t expected_size;
static uint16_t received_size;
static uint32_t expected_crc32;
static bool receiving;
static bool recovery_requested;
static uint8_t transaction_id;
static uint16_t last_sequence;
static uint16_t last_chunk_offset;
static uint8_t last_chunk_length;
static bool last_chunk_valid;

static uint16_t read_le16(const uint8_t *data) {
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

static uint32_t read_le32(const uint8_t *data) {
    return (uint32_t)data[0] | ((uint32_t)data[1] << 8) | ((uint32_t)data[2] << 16) |
           ((uint32_t)data[3] << 24);
}

static void write_le32(uint8_t *data, uint32_t value) {
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
    data[2] = (uint8_t)(value >> 16);
    data[3] = (uint8_t)(value >> 24);
}

void esc_firmware_update_reset(void) {
    target = 0;
    motor_mask = 0;
    expected_size = 0;
    received_size = 0;
    expected_crc32 = 0;
    receiving = false;
    recovery_requested = false;
    transaction_id = 0;
    last_sequence = 0;
    last_chunk_offset = 0;
    last_chunk_length = 0;
    last_chunk_valid = false;
}

bool esc_firmware_update_parse_control(const uint8_t *packet,
                                       esc_firmware_update_command_t *command,
                                       esc_firmware_update_error_t *error) {
    if (packet[0] != ESC_FIRMWARE_USB_CONTROL_START_BYTE ||
        usb_calculate_checksum(packet, ESC_FIRMWARE_USB_CONTROL_PACKET_SIZE - 1) !=
            packet[ESC_FIRMWARE_USB_CONTROL_PACKET_SIZE - 1]) {
        *error = ESC_FIRMWARE_UPDATE_ERROR_BAD_PACKET;
        return false;
    }

    *command = (esc_firmware_update_command_t)packet[1];
    uint8_t request_transaction_id = packet[2];
    if (*command == ESC_FIRMWARE_UPDATE_COMMAND_ABORT) {
        esc_firmware_update_reset();
        *error = ESC_FIRMWARE_UPDATE_ERROR_NONE;
        return true;
    }
    if (*command == ESC_FIRMWARE_UPDATE_COMMAND_QUERY_OFFSET) {
        if (!receiving || request_transaction_id != transaction_id) {
            *error = ESC_FIRMWARE_UPDATE_ERROR_BAD_SEQUENCE;
            return false;
        }
        *error = ESC_FIRMWARE_UPDATE_ERROR_NONE;
        return true;
    }
    if (*command == ESC_FIRMWARE_UPDATE_COMMAND_COMMIT) {
        if (!receiving || request_transaction_id != transaction_id ||
            received_size != expected_size) {
            *error = ESC_FIRMWARE_UPDATE_ERROR_BAD_SEQUENCE;
            return false;
        }
        *error = ESC_FIRMWARE_UPDATE_ERROR_NONE;
        return true;
    }
    if (*command == ESC_FIRMWARE_UPDATE_COMMAND_SCAN ||
        *command == ESC_FIRMWARE_UPDATE_COMMAND_RECOVER_SCAN) {
        if (receiving) {
            *error = ESC_FIRMWARE_UPDATE_ERROR_BAD_SEQUENCE;
            return false;
        }
        esc_firmware_update_reset();
        transaction_id = request_transaction_id;
        *error = ESC_FIRMWARE_UPDATE_ERROR_NONE;
        return true;
    }
    if (*command != ESC_FIRMWARE_UPDATE_COMMAND_BEGIN &&
        *command != ESC_FIRMWARE_UPDATE_COMMAND_RECOVER_BEGIN) {
        *error = ESC_FIRMWARE_UPDATE_ERROR_BAD_PACKET;
        return false;
    }

    uint16_t size = read_le16(&packet[3]);
    uint32_t crc32 = read_le32(&packet[5]);
    uint8_t engine = packet[9] & (uint8_t)~ESC_FIRMWARE_CHOSEN_BY_HAND;
    // Whether the size fits the ESC's chip is checked before anything is written.
    if ((engine != ESC_ENGINE_AM32 && engine != ESC_ENGINE_BLUEJAY) || packet[10] == 0 ||
        size == 0 || size > ESC_FIRMWARE_MAX_IMAGE_SIZE ||
        size % ESC_FIRMWARE_IMAGE_SIZE_STEP != 0) {
        *error = ESC_FIRMWARE_UPDATE_ERROR_INVALID_IMAGE;
        return false;
    }

    bool duplicate_begin =
        receiving && request_transaction_id == transaction_id && size == expected_size &&
        crc32 == expected_crc32 && packet[9] == target && packet[10] == motor_mask &&
        recovery_requested == (*command == ESC_FIRMWARE_UPDATE_COMMAND_RECOVER_BEGIN);
    if (duplicate_begin) {
        *error = ESC_FIRMWARE_UPDATE_ERROR_NONE;
        return true;
    }

    target = packet[9];
    motor_mask = packet[10];
    expected_size = size;
    received_size = 0;
    expected_crc32 = crc32;
    receiving = true;
    transaction_id = request_transaction_id;
    last_sequence = 0;
    recovery_requested = *command == ESC_FIRMWARE_UPDATE_COMMAND_RECOVER_BEGIN;
    last_chunk_valid = false;
    *error = ESC_FIRMWARE_UPDATE_ERROR_NONE;
    return true;
}

bool esc_firmware_update_receive_data(const uint8_t *packet, esc_firmware_update_error_t *error) {
    if (packet[0] != ESC_FIRMWARE_USB_DATA_START_BYTE ||
        usb_calculate_checksum(packet, ESC_FIRMWARE_USB_DATA_PACKET_SIZE - 1) !=
            packet[ESC_FIRMWARE_USB_DATA_PACKET_SIZE - 1]) {
        *error = ESC_FIRMWARE_UPDATE_ERROR_BAD_PACKET;
        return false;
    }
    if (!receiving) {
        *error = ESC_FIRMWARE_UPDATE_ERROR_BAD_SEQUENCE;
        return false;
    }

    uint8_t packet_transaction_id = packet[1];
    uint16_t sequence = read_le16(&packet[2]);
    uint16_t offset = read_le16(&packet[4]);
    uint8_t length = packet[6];
    if (length == 0 || length > ESC_FIRMWARE_USB_DATA_PAYLOAD_SIZE ||
        (uint32_t)offset + length > expected_size || packet_transaction_id != transaction_id) {
        *error = ESC_FIRMWARE_UPDATE_ERROR_BAD_SEQUENCE;
        return false;
    }

    // The host retries a chunk if its acknowledgement is lost. Accept an
    // identical repeat of the most recently stored chunk without advancing
    // the image offset so that one missed USB status packet is recoverable.
    if (last_chunk_valid && offset == last_chunk_offset && length == last_chunk_length &&
        sequence == last_sequence && memcmp(&image_buffer[offset], &packet[7], length) == 0) {
        *error = ESC_FIRMWARE_UPDATE_ERROR_NONE;
        return true;
    }
    if (offset != received_size || sequence != (uint16_t)(last_sequence + 1)) {
        *error = ESC_FIRMWARE_UPDATE_ERROR_BAD_SEQUENCE;
        return false;
    }

    memcpy(&image_buffer[offset], &packet[7], length);
    received_size += length;
    last_sequence = sequence;
    last_chunk_offset = offset;
    last_chunk_length = length;
    last_chunk_valid = true;
    *error = ESC_FIRMWARE_UPDATE_ERROR_NONE;
    return true;
}

bool esc_firmware_update_receiving(void) {
    return receiving;
}

bool esc_firmware_update_recovery_requested(void) {
    return recovery_requested;
}

uint32_t esc_firmware_update_crc32(const uint8_t *data, size_t length) {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < length; ++i) {
        crc ^= data[i];
        for (uint8_t bit = 0; bit < 8; ++bit) {
            uint32_t mask = 0u - (crc & 1u);
            crc = (crc >> 1) ^ (0xEDB88320u & mask);
        }
    }
    return ~crc;
}

bool esc_firmware_update_validate_image(esc_firmware_update_error_t *error) {
    if (!receiving || received_size != expected_size) {
        *error = ESC_FIRMWARE_UPDATE_ERROR_BAD_SEQUENCE;
        return false;
    }
    if (esc_firmware_update_crc32(image_buffer, received_size) != expected_crc32) {
        *error = ESC_FIRMWARE_UPDATE_ERROR_IMAGE_CRC;
        return false;
    }
    *error = ESC_FIRMWARE_UPDATE_ERROR_NONE;
    return true;
}

const uint8_t *esc_firmware_update_image(void) {
    return image_buffer;
}

uint16_t esc_firmware_update_image_size(void) {
    return expected_size;
}

esc_engine_t esc_firmware_update_engine(void) {
    return (esc_engine_t)(target & (uint8_t)~ESC_FIRMWARE_CHOSEN_BY_HAND);
}

bool esc_firmware_update_chosen_by_hand(void) {
    return (target & ESC_FIRMWARE_CHOSEN_BY_HAND) != 0;
}

uint8_t esc_firmware_update_motor_mask(void) {
    return motor_mask;
}

uint16_t esc_firmware_update_received_size(void) {
    return received_size;
}

uint8_t esc_firmware_update_transaction_id(void) {
    return transaction_id;
}

uint16_t esc_firmware_update_last_sequence(void) {
    return last_sequence;
}

void esc_firmware_update_send_status(esc_firmware_update_status_t status, uint8_t motor,
                                     esc_firmware_update_error_t error, uint32_t value) {
    uint8_t packet[ESC_FIRMWARE_USB_STATUS_PACKET_SIZE] = {
        ESC_FIRMWARE_USB_STATUS_START_BYTE,
        (uint8_t)status,
        motor,
        (uint8_t)error,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
    };
    write_le32(&packet[4], value);
    packet[8] = transaction_id;
    packet[9] = (uint8_t)last_sequence;
    packet[10] = (uint8_t)(last_sequence >> 8);
    packet[ESC_FIRMWARE_USB_STATUS_PACKET_SIZE - 1] =
        usb_calculate_checksum(packet, ESC_FIRMWARE_USB_STATUS_PACKET_SIZE - 1);
    (void)usb_tx_packet(packet, sizeof(packet), true);
}

void esc_firmware_update_send_esc(uint8_t motor, const esc_identity_t *esc) {
    uint8_t packet[ESC_FIRMWARE_USB_ESC_PACKET_SIZE] = {
        ESC_FIRMWARE_USB_ESC_START_BYTE,
        transaction_id,
        motor,
        (uint8_t)esc->state,
        (uint8_t)esc->engine,
        esc->chip,
        esc->interrupted ? 1u : 0u,
    };
    memcpy(&packet[7], esc->name, ESC_FIRMWARE_BOARD_NAME_SIZE);
    packet[ESC_FIRMWARE_USB_ESC_PACKET_SIZE - 1] =
        usb_calculate_checksum(packet, ESC_FIRMWARE_USB_ESC_PACKET_SIZE - 1);
    (void)usb_tx_packet(packet, sizeof(packet), true);
}
