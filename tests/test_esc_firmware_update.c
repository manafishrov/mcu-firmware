#include "esc_firmware/update.h"
#include "unity/unity.h"
#include "usb_comm.h"
#include <stdint.h>
#include <string.h>

#define TEST_IMAGE_SIZE 27648u
#define TEST_MOTORS 0x0Fu

static void make_control_packet(uint8_t *packet, esc_firmware_update_command_t command,
                                const uint8_t *image) {
    memset(packet, 0, ESC_FIRMWARE_USB_CONTROL_PACKET_SIZE);
    packet[0] = ESC_FIRMWARE_USB_CONTROL_START_BYTE;
    packet[1] = (uint8_t)command;
    packet[2] = 1;
    if (command == ESC_FIRMWARE_UPDATE_COMMAND_BEGIN ||
        command == ESC_FIRMWARE_UPDATE_COMMAND_RECOVER_BEGIN) {
        packet[3] = (uint8_t)TEST_IMAGE_SIZE;
        packet[4] = (uint8_t)(TEST_IMAGE_SIZE >> 8);
        uint32_t crc = esc_firmware_update_crc32(image, TEST_IMAGE_SIZE);
        packet[5] = (uint8_t)crc;
        packet[6] = (uint8_t)(crc >> 8);
        packet[7] = (uint8_t)(crc >> 16);
        packet[8] = (uint8_t)(crc >> 24);
        packet[9] = ESC_ENGINE_AM32;
        packet[10] = TEST_MOTORS;
    }
    packet[ESC_FIRMWARE_USB_CONTROL_PACKET_SIZE - 1] =
        usb_calculate_checksum(packet, ESC_FIRMWARE_USB_CONTROL_PACKET_SIZE - 1);
}

static void receive_image(const uint8_t *image) {
    uint8_t packet[ESC_FIRMWARE_USB_DATA_PACKET_SIZE];
    uint16_t sequence = 1;
    for (uint16_t offset = 0; offset < TEST_IMAGE_SIZE;
         offset += ESC_FIRMWARE_USB_DATA_PAYLOAD_SIZE) {
        memset(packet, 0, sizeof(packet));
        packet[0] = ESC_FIRMWARE_USB_DATA_START_BYTE;
        packet[1] = 1;
        packet[2] = (uint8_t)sequence;
        packet[3] = (uint8_t)(sequence >> 8);
        packet[4] = (uint8_t)offset;
        packet[5] = (uint8_t)(offset >> 8);
        uint16_t remaining = TEST_IMAGE_SIZE - offset;
        uint8_t length = remaining < ESC_FIRMWARE_USB_DATA_PAYLOAD_SIZE
                             ? (uint8_t)remaining
                             : ESC_FIRMWARE_USB_DATA_PAYLOAD_SIZE;
        packet[6] = length;
        memcpy(&packet[7], &image[offset], length);
        packet[ESC_FIRMWARE_USB_DATA_PACKET_SIZE - 1] =
            usb_calculate_checksum(packet, ESC_FIRMWARE_USB_DATA_PACKET_SIZE - 1);
        esc_firmware_update_error_t error;
        TEST_ASSERT_TRUE(esc_firmware_update_receive_data(packet, &error));
        TEST_ASSERT_EQUAL(ESC_FIRMWARE_UPDATE_ERROR_NONE, error);
        sequence++;
    }
}

static void make_valid_image(uint8_t *image) {
    for (size_t i = 0; i < TEST_IMAGE_SIZE; ++i) {
        image[i] = (uint8_t)(i * 7u + 3u);
    }
}

static void test_esc_firmware_crc32_matches_standard_vector(void) {
    const uint8_t value[] = "123456789";
    TEST_ASSERT_EQUAL_HEX32(0xCBF43926, esc_firmware_update_crc32(value, sizeof(value) - 1));
}

static void test_esc_firmware_update_accepts_complete_target_image(void) {
    static uint8_t image[TEST_IMAGE_SIZE];
    uint8_t control[ESC_FIRMWARE_USB_CONTROL_PACKET_SIZE];
    make_valid_image(image);
    make_control_packet(control, ESC_FIRMWARE_UPDATE_COMMAND_BEGIN, image);

    esc_firmware_update_command_t command;
    esc_firmware_update_error_t error;
    TEST_ASSERT_TRUE(esc_firmware_update_parse_control(control, &command, &error));
    TEST_ASSERT_EQUAL(ESC_FIRMWARE_UPDATE_COMMAND_BEGIN, command);
    receive_image(image);
    TEST_ASSERT_EQUAL_UINT16(TEST_IMAGE_SIZE, esc_firmware_update_received_size());
    TEST_ASSERT_TRUE(esc_firmware_update_validate_image(&error));
    TEST_ASSERT_EQUAL(ESC_FIRMWARE_UPDATE_ERROR_NONE, error);
}

static void test_esc_firmware_update_rejects_out_of_order_chunk(void) {
    static uint8_t image[TEST_IMAGE_SIZE];
    uint8_t control[ESC_FIRMWARE_USB_CONTROL_PACKET_SIZE];
    uint8_t data[ESC_FIRMWARE_USB_DATA_PACKET_SIZE] = {0};
    make_valid_image(image);
    make_control_packet(control, ESC_FIRMWARE_UPDATE_COMMAND_BEGIN, image);

    esc_firmware_update_command_t command;
    esc_firmware_update_error_t error;
    TEST_ASSERT_TRUE(esc_firmware_update_parse_control(control, &command, &error));
    data[0] = ESC_FIRMWARE_USB_DATA_START_BYTE;
    data[1] = 1;
    data[2] = 1;
    data[4] = 128;
    data[6] = ESC_FIRMWARE_USB_DATA_PAYLOAD_SIZE;
    data[ESC_FIRMWARE_USB_DATA_PACKET_SIZE - 1] =
        usb_calculate_checksum(data, ESC_FIRMWARE_USB_DATA_PACKET_SIZE - 1);

    TEST_ASSERT_FALSE(esc_firmware_update_receive_data(data, &error));
    TEST_ASSERT_EQUAL(ESC_FIRMWARE_UPDATE_ERROR_BAD_SEQUENCE, error);
}

static void test_esc_firmware_update_tracks_recovery_transaction(void) {
    static uint8_t image[TEST_IMAGE_SIZE];
    uint8_t control[ESC_FIRMWARE_USB_CONTROL_PACKET_SIZE];
    make_valid_image(image);
    make_control_packet(control, ESC_FIRMWARE_UPDATE_COMMAND_RECOVER_BEGIN, image);

    esc_firmware_update_command_t command;
    esc_firmware_update_error_t error;
    TEST_ASSERT_TRUE(esc_firmware_update_parse_control(control, &command, &error));
    TEST_ASSERT_EQUAL(ESC_FIRMWARE_UPDATE_COMMAND_RECOVER_BEGIN, command);
    TEST_ASSERT_TRUE(esc_firmware_update_recovery_requested());

    make_control_packet(control, ESC_FIRMWARE_UPDATE_COMMAND_ABORT, image);
    TEST_ASSERT_TRUE(esc_firmware_update_parse_control(control, &command, &error));
    TEST_ASSERT_FALSE(esc_firmware_update_recovery_requested());
}

static void test_esc_firmware_update_accepts_duplicate_last_chunk(void) {
    static uint8_t image[TEST_IMAGE_SIZE];
    uint8_t control[ESC_FIRMWARE_USB_CONTROL_PACKET_SIZE];
    uint8_t data[ESC_FIRMWARE_USB_DATA_PACKET_SIZE] = {0};
    make_valid_image(image);
    make_control_packet(control, ESC_FIRMWARE_UPDATE_COMMAND_BEGIN, image);

    esc_firmware_update_command_t command;
    esc_firmware_update_error_t error;
    TEST_ASSERT_TRUE(esc_firmware_update_parse_control(control, &command, &error));
    TEST_ASSERT_TRUE(esc_firmware_update_receiving());

    data[0] = ESC_FIRMWARE_USB_DATA_START_BYTE;
    data[1] = 1;
    data[2] = 1;
    data[6] = ESC_FIRMWARE_USB_DATA_PAYLOAD_SIZE;
    memcpy(&data[7], image, ESC_FIRMWARE_USB_DATA_PAYLOAD_SIZE);
    data[ESC_FIRMWARE_USB_DATA_PACKET_SIZE - 1] =
        usb_calculate_checksum(data, ESC_FIRMWARE_USB_DATA_PACKET_SIZE - 1);

    TEST_ASSERT_TRUE(esc_firmware_update_receive_data(data, &error));
    TEST_ASSERT_EQUAL_UINT16(ESC_FIRMWARE_USB_DATA_PAYLOAD_SIZE,
                             esc_firmware_update_received_size());
    TEST_ASSERT_TRUE(esc_firmware_update_receive_data(data, &error));
    TEST_ASSERT_EQUAL(ESC_FIRMWARE_UPDATE_ERROR_NONE, error);
    TEST_ASSERT_EQUAL_UINT16(ESC_FIRMWARE_USB_DATA_PAYLOAD_SIZE,
                             esc_firmware_update_received_size());

    make_control_packet(control, ESC_FIRMWARE_UPDATE_COMMAND_ABORT, image);
    TEST_ASSERT_TRUE(esc_firmware_update_parse_control(control, &command, &error));
    TEST_ASSERT_FALSE(esc_firmware_update_receiving());
}

static void test_esc_firmware_update_rejects_partial_repeat_of_last_chunk(void) {
    static uint8_t image[TEST_IMAGE_SIZE];
    uint8_t control[ESC_FIRMWARE_USB_CONTROL_PACKET_SIZE];
    uint8_t data[ESC_FIRMWARE_USB_DATA_PACKET_SIZE] = {0};
    make_valid_image(image);
    make_control_packet(control, ESC_FIRMWARE_UPDATE_COMMAND_BEGIN, image);

    esc_firmware_update_command_t command;
    esc_firmware_update_error_t error;
    TEST_ASSERT_TRUE(esc_firmware_update_parse_control(control, &command, &error));

    data[0] = ESC_FIRMWARE_USB_DATA_START_BYTE;
    data[1] = 1;
    data[2] = 1;
    data[6] = ESC_FIRMWARE_USB_DATA_PAYLOAD_SIZE;
    memcpy(&data[7], image, ESC_FIRMWARE_USB_DATA_PAYLOAD_SIZE);
    data[ESC_FIRMWARE_USB_DATA_PACKET_SIZE - 1] =
        usb_calculate_checksum(data, ESC_FIRMWARE_USB_DATA_PACKET_SIZE - 1);
    TEST_ASSERT_TRUE(esc_firmware_update_receive_data(data, &error));

    const uint16_t partial_offset = ESC_FIRMWARE_USB_DATA_PAYLOAD_SIZE / 2;
    data[4] = (uint8_t)partial_offset;
    data[5] = (uint8_t)(partial_offset >> 8);
    data[6] = ESC_FIRMWARE_USB_DATA_PAYLOAD_SIZE / 2;
    memcpy(&data[7], &image[partial_offset], data[6]);
    memset(&data[7 + data[6]], 0, ESC_FIRMWARE_USB_DATA_PAYLOAD_SIZE - data[6]);
    data[ESC_FIRMWARE_USB_DATA_PACKET_SIZE - 1] =
        usb_calculate_checksum(data, ESC_FIRMWARE_USB_DATA_PACKET_SIZE - 1);

    TEST_ASSERT_FALSE(esc_firmware_update_receive_data(data, &error));
    TEST_ASSERT_EQUAL(ESC_FIRMWARE_UPDATE_ERROR_BAD_SEQUENCE, error);
}

static bool begin_accepted(uint8_t target, uint8_t motors, uint16_t size) {
    static uint8_t image[TEST_IMAGE_SIZE];
    uint8_t packet[ESC_FIRMWARE_USB_CONTROL_PACKET_SIZE];
    esc_firmware_update_reset();
    make_control_packet(packet, ESC_FIRMWARE_UPDATE_COMMAND_BEGIN, image);
    packet[3] = (uint8_t)size;
    packet[4] = (uint8_t)(size >> 8);
    packet[9] = target;
    packet[10] = motors;
    packet[ESC_FIRMWARE_USB_CONTROL_PACKET_SIZE - 1] =
        usb_calculate_checksum(packet, ESC_FIRMWARE_USB_CONTROL_PACKET_SIZE - 1);
    esc_firmware_update_command_t command;
    esc_firmware_update_error_t error;
    bool accepted = esc_firmware_update_parse_control(packet, &command, &error);
    TEST_ASSERT_EQUAL(
        accepted ? ESC_FIRMWARE_UPDATE_ERROR_NONE : ESC_FIRMWARE_UPDATE_ERROR_INVALID_IMAGE, error);
    return accepted;
}

static void test_esc_firmware_update_selects_engine_and_motors(void) {
    const uint8_t by_hand = ESC_ENGINE_BLUEJAY | ESC_FIRMWARE_CHOSEN_BY_HAND;
    TEST_ASSERT_TRUE(begin_accepted(ESC_ENGINE_AM32, 0xFF, ESC_FIRMWARE_MAX_IMAGE_SIZE));
    TEST_ASSERT_EQUAL(ESC_ENGINE_AM32, esc_firmware_update_engine());
    TEST_ASSERT_FALSE(esc_firmware_update_chosen_by_hand());
    TEST_ASSERT_TRUE(begin_accepted(by_hand, 0x10, 0x1C00));
    TEST_ASSERT_EQUAL(ESC_ENGINE_BLUEJAY, esc_firmware_update_engine());
    TEST_ASSERT_TRUE(esc_firmware_update_chosen_by_hand());
    TEST_ASSERT_EQUAL_HEX8(0x10, esc_firmware_update_motor_mask());

    TEST_ASSERT_FALSE(begin_accepted(ESC_ENGINE_NONE, 0xFF, 0x1C00));
    TEST_ASSERT_FALSE(begin_accepted(1, 0xFF, TEST_IMAGE_SIZE)); // what older Pi firmware sends
    TEST_ASSERT_FALSE(begin_accepted(4, 0xFF, 0x1C00));
    TEST_ASSERT_FALSE(begin_accepted(ESC_ENGINE_AM32, 0, TEST_IMAGE_SIZE));
    TEST_ASSERT_FALSE(begin_accepted(ESC_ENGINE_AM32, 0xFF, 0));
    TEST_ASSERT_FALSE(begin_accepted(ESC_ENGINE_AM32, 0xFF, TEST_IMAGE_SIZE + 1));
    TEST_ASSERT_FALSE(begin_accepted(ESC_ENGINE_AM32, 0xFF,
                                     ESC_FIRMWARE_MAX_IMAGE_SIZE + ESC_FIRMWARE_IMAGE_SIZE_STEP));
}

static void test_esc_firmware_update_scans_only_between_uploads(void) {
    static uint8_t image[TEST_IMAGE_SIZE];
    uint8_t control[ESC_FIRMWARE_USB_CONTROL_PACKET_SIZE];
    esc_firmware_update_command_t command;
    esc_firmware_update_error_t error;
    esc_firmware_update_reset();
    make_control_packet(control, ESC_FIRMWARE_UPDATE_COMMAND_SCAN, image);
    TEST_ASSERT_TRUE(esc_firmware_update_parse_control(control, &command, &error));
    TEST_ASSERT_EQUAL(ESC_FIRMWARE_UPDATE_COMMAND_SCAN, command);
    TEST_ASSERT_FALSE(esc_firmware_update_receiving());
    TEST_ASSERT_EQUAL_UINT8(1, esc_firmware_update_transaction_id());

    uint8_t begin[ESC_FIRMWARE_USB_CONTROL_PACKET_SIZE];
    make_control_packet(begin, ESC_FIRMWARE_UPDATE_COMMAND_BEGIN, image);
    TEST_ASSERT_TRUE(esc_firmware_update_parse_control(begin, &command, &error));
    TEST_ASSERT_FALSE(esc_firmware_update_parse_control(control, &command, &error));
    TEST_ASSERT_EQUAL(ESC_FIRMWARE_UPDATE_ERROR_BAD_SEQUENCE, error);
    TEST_ASSERT_TRUE(esc_firmware_update_receiving());
}

static void test_esc_firmware_update_rejects_image_crc_mismatch(void) {
    static uint8_t image[TEST_IMAGE_SIZE];
    uint8_t control[ESC_FIRMWARE_USB_CONTROL_PACKET_SIZE];
    make_valid_image(image);
    make_control_packet(control, ESC_FIRMWARE_UPDATE_COMMAND_BEGIN, image);
    image[16] ^= 1;

    esc_firmware_update_command_t command;
    esc_firmware_update_error_t error;
    TEST_ASSERT_TRUE(esc_firmware_update_parse_control(control, &command, &error));
    receive_image(image);
    TEST_ASSERT_FALSE(esc_firmware_update_validate_image(&error));
    TEST_ASSERT_EQUAL(ESC_FIRMWARE_UPDATE_ERROR_IMAGE_CRC, error);
}

static void test_esc_firmware_update_rejects_commit_before_upload_completes(void) {
    static uint8_t image[TEST_IMAGE_SIZE];
    uint8_t control[ESC_FIRMWARE_USB_CONTROL_PACKET_SIZE];
    make_valid_image(image);
    make_control_packet(control, ESC_FIRMWARE_UPDATE_COMMAND_BEGIN, image);

    esc_firmware_update_command_t command;
    esc_firmware_update_error_t error;
    TEST_ASSERT_TRUE(esc_firmware_update_parse_control(control, &command, &error));
    make_control_packet(control, ESC_FIRMWARE_UPDATE_COMMAND_COMMIT, image);
    TEST_ASSERT_FALSE(esc_firmware_update_parse_control(control, &command, &error));
    TEST_ASSERT_EQUAL(ESC_FIRMWARE_UPDATE_ERROR_BAD_SEQUENCE, error);
}

void test_esc_firmware_update(void) {
    RUN_TEST(test_esc_firmware_crc32_matches_standard_vector);
    RUN_TEST(test_esc_firmware_update_accepts_complete_target_image);
    RUN_TEST(test_esc_firmware_update_rejects_out_of_order_chunk);
    RUN_TEST(test_esc_firmware_update_tracks_recovery_transaction);
    RUN_TEST(test_esc_firmware_update_accepts_duplicate_last_chunk);
    RUN_TEST(test_esc_firmware_update_rejects_partial_repeat_of_last_chunk);
    RUN_TEST(test_esc_firmware_update_selects_engine_and_motors);
    RUN_TEST(test_esc_firmware_update_scans_only_between_uploads);
    RUN_TEST(test_esc_firmware_update_rejects_image_crc_mismatch);
    RUN_TEST(test_esc_firmware_update_rejects_commit_before_upload_completes);
}
