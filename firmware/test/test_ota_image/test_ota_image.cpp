// Host tests of the check that keeps a factory image, and another board's, out of an app slot. The images are built
// the way the release build lays them out: the app image starts with its own header, the factory image with the
// bootloader's.

#include <unity.h>

#include <vector>
#include <ota_image.h>

namespace {

using board::FREENOVE_S3_CAM;
using board::FREENOVE_S3_CAM_TOF;
using board::MAIN_BOARD;

std::vector<uint8_t> unnamedImage() {
    std::vector<uint8_t> head(512, 0x11);
    head[0] = 0xE9;
    head[12] = 9; // chip id ESP32-S3
    const uint32_t magic = 0xABCD5432;
    for (int i = 0; i < 4; ++i) head[32 + i] = (magic >> (8 * i)) & 0xFF;
    return head;
}

std::vector<uint8_t> imageFor(const board::Board& board) {
    auto head = unnamedImage();
    const ota_image::BoardDescription description = ota_image::describe(board);
    memcpy(head.data() + 288, &description, sizeof(description));
    return head;
}

const char* refusal(const std::vector<uint8_t>& head, const board::Board& board) {
    return ota_image::refusal(head.data(), head.size(), board);
}

} // namespace

void setUp() {}
void tearDown() {}

void test_each_board_takes_its_own_image() {
    TEST_ASSERT_NULL(refusal(imageFor(FREENOVE_S3_CAM), FREENOVE_S3_CAM));
    TEST_ASSERT_NULL(refusal(imageFor(MAIN_BOARD), MAIN_BOARD));
    TEST_ASSERT_NULL(refusal(imageFor(FREENOVE_S3_CAM_TOF), FREENOVE_S3_CAM));
}

void test_an_image_for_another_board_is_refused() {
    TEST_ASSERT_EQUAL_STRING("The image is for another board", refusal(imageFor(FREENOVE_S3_CAM), MAIN_BOARD));
    TEST_ASSERT_EQUAL_STRING("The image is for another board", refusal(imageFor(MAIN_BOARD), FREENOVE_S3_CAM));
}

void test_only_the_first_robot_takes_an_image_from_before_they_named_their_board() {
    TEST_ASSERT_NULL(refusal(unnamedImage(), FREENOVE_S3_CAM));
    TEST_ASSERT_EQUAL_STRING("The image does not name the board it is for", refusal(unnamedImage(), MAIN_BOARD));
}

// The bootloader is an image too, so it opens with 0xE9, but its first segment holds
// esp_bootloader_desc_t (a 0x50 magic byte), not the app descriptor.
void test_a_factory_image_is_refused() {
    auto head = imageFor(FREENOVE_S3_CAM);
    head[32] = 0x50;
    TEST_ASSERT_NOT_NULL(refusal(head, FREENOVE_S3_CAM));
}

void test_a_file_that_is_no_image_is_refused() {
    auto head = imageFor(FREENOVE_S3_CAM);
    head[0] = 0x7F; // an ELF file, say
    TEST_ASSERT_NOT_NULL(refusal(head, FREENOVE_S3_CAM));
}

void test_too_few_bytes_to_tell_are_refused() {
    auto head = imageFor(FREENOVE_S3_CAM);
    head.resize(ota_image::HEAD_SIZE);
    TEST_ASSERT_NULL(refusal(head, FREENOVE_S3_CAM));
    head.pop_back();
    TEST_ASSERT_NOT_NULL(refusal(head, FREENOVE_S3_CAM));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_each_board_takes_its_own_image);
    RUN_TEST(test_an_image_for_another_board_is_refused);
    RUN_TEST(test_only_the_first_robot_takes_an_image_from_before_they_named_their_board);
    RUN_TEST(test_a_factory_image_is_refused);
    RUN_TEST(test_a_file_that_is_no_image_is_refused);
    RUN_TEST(test_too_few_bytes_to_tell_are_refused);
    return UNITY_END();
}
