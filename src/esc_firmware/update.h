#ifndef ESC_FIRMWARE_UPDATE_H
#define ESC_FIRMWARE_UPDATE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define ESC_FIRMWARE_USB_CONTROL_START_BYTE 0xE7
#define ESC_FIRMWARE_USB_DATA_START_BYTE 0xE8
#define ESC_FIRMWARE_USB_STATUS_START_BYTE 0xE9
#define ESC_FIRMWARE_USB_ESC_START_BYTE 0xEA

#define ESC_FIRMWARE_USB_CONTROL_PACKET_SIZE 12
#define ESC_FIRMWARE_USB_DATA_PAYLOAD_SIZE 56
#define ESC_FIRMWARE_USB_DATA_PACKET_SIZE 64
#define ESC_FIRMWARE_USB_STATUS_PACKET_SIZE 12
#define ESC_FIRMWARE_USB_ESC_PACKET_SIZE 40

// The largest application of any supported chip.
#define ESC_FIRMWARE_MAX_IMAGE_SIZE 0xE800u
#define ESC_FIRMWARE_IMAGE_SIZE_STEP 256u
#define ESC_FIRMWARE_BOARD_NAME_SIZE 32

typedef enum {
    ESC_ENGINE_NONE = 0,
    ESC_ENGINE_AM32 = 2,
    ESC_ENGINE_BLUEJAY = 3, // also BLHeli_S, which Bluejay replaces
} esc_engine_t;

// Set together with the engine when the user, not the ESC, named the board.
#define ESC_FIRMWARE_CHOSEN_BY_HAND 0x80u

typedef enum {
    ESC_STATE_ABSENT = 0,      // its bootloader did not answer
    ESC_STATE_IDENTIFIED = 1,  // name says which board it is
    ESC_STATE_UNNAMED = 2,     // can be flashed, but did not say which board it is
    ESC_STATE_UNSUPPORTED = 3, // another bootloader or chip
} esc_state_t;

typedef struct {
    esc_state_t state;
    esc_engine_t engine;
    uint8_t chip;     // AM32: flash layout code. Bluejay: low byte of the chip signature.
    bool interrupted; // an earlier flash did not finish
    char name[ESC_FIRMWARE_BOARD_NAME_SIZE + 1];
} esc_identity_t;

typedef enum {
    ESC_FIRMWARE_UPDATE_COMMAND_BEGIN = 1,
    ESC_FIRMWARE_UPDATE_COMMAND_COMMIT = 2,
    ESC_FIRMWARE_UPDATE_COMMAND_ABORT = 3,
    ESC_FIRMWARE_UPDATE_COMMAND_RECOVER_BEGIN = 4,
    ESC_FIRMWARE_UPDATE_COMMAND_QUERY_OFFSET = 5,
    ESC_FIRMWARE_UPDATE_COMMAND_SCAN = 6,
    ESC_FIRMWARE_UPDATE_COMMAND_RECOVER_SCAN = 7,
} esc_firmware_update_command_t;

typedef enum {
    ESC_FIRMWARE_UPDATE_STATUS_READY = 1,
    ESC_FIRMWARE_UPDATE_STATUS_RECEIVED = 2,
    ESC_FIRMWARE_UPDATE_STATUS_ENTERING_BOOTLOADER = 3,
    ESC_FIRMWARE_UPDATE_STATUS_MOTOR_BEGIN = 4,
    ESC_FIRMWARE_UPDATE_STATUS_MOTOR_DONE = 5,
    ESC_FIRMWARE_UPDATE_STATUS_COMPLETE = 6,
    ESC_FIRMWARE_UPDATE_STATUS_FAILED = 7,
    ESC_FIRMWARE_UPDATE_STATUS_ABORTED = 8,
    ESC_FIRMWARE_UPDATE_STATUS_RECOVERY_REQUIRED = 9,
    ESC_FIRMWARE_UPDATE_STATUS_MOTOR_SKIPPED = 10,
    ESC_FIRMWARE_UPDATE_STATUS_SCAN_COMPLETE = 11,
} esc_firmware_update_status_t;

typedef enum {
    ESC_FIRMWARE_UPDATE_ERROR_NONE = 0,
    ESC_FIRMWARE_UPDATE_ERROR_BAD_PACKET = 1,
    ESC_FIRMWARE_UPDATE_ERROR_NOT_DSHOT = 2,
    ESC_FIRMWARE_UPDATE_ERROR_THRUSTERS_ACTIVE = 3,
    ESC_FIRMWARE_UPDATE_ERROR_INVALID_IMAGE = 4,
    ESC_FIRMWARE_UPDATE_ERROR_BAD_SEQUENCE = 5,
    ESC_FIRMWARE_UPDATE_ERROR_IMAGE_CRC = 6,
    ESC_FIRMWARE_UPDATE_ERROR_BOOTLOADER_CONNECT = 7,
    ESC_FIRMWARE_UPDATE_ERROR_WRONG_TARGET = 8,
    ESC_FIRMWARE_UPDATE_ERROR_PROGRAM = 9,
    ESC_FIRMWARE_UPDATE_ERROR_VERIFY = 10,
    ESC_FIRMWARE_UPDATE_ERROR_WRONG_BOARD = 11,
} esc_firmware_update_error_t;

void esc_firmware_update_reset(void);
bool esc_firmware_update_parse_control(const uint8_t *packet,
                                       esc_firmware_update_command_t *command,
                                       esc_firmware_update_error_t *error);
bool esc_firmware_update_receive_data(const uint8_t *packet, esc_firmware_update_error_t *error);
bool esc_firmware_update_receiving(void);
bool esc_firmware_update_recovery_requested(void);
bool esc_firmware_update_validate_image(esc_firmware_update_error_t *error);
const uint8_t *esc_firmware_update_image(void);
uint16_t esc_firmware_update_image_size(void);
esc_engine_t esc_firmware_update_engine(void);
bool esc_firmware_update_chosen_by_hand(void);
uint8_t esc_firmware_update_motor_mask(void);
uint16_t esc_firmware_update_received_size(void);
uint8_t esc_firmware_update_transaction_id(void);
uint16_t esc_firmware_update_last_sequence(void);
uint32_t esc_firmware_update_crc32(const uint8_t *data, size_t length);
void esc_firmware_update_send_status(esc_firmware_update_status_t status, uint8_t motor,
                                     esc_firmware_update_error_t error, uint32_t value);
void esc_firmware_update_send_esc(uint8_t motor, const esc_identity_t *esc);

#endif
