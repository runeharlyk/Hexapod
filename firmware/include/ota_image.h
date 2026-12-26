#pragma once

#include <board.h>
#include <cstddef>
#include <cstdint>
#include <cstring>

// What the start of an application image looks like (ESP-IDF app image format): the image header's
// 0xE9, then esp_app_desc_t right after the 24-byte image header and the first 8-byte segment header, then the
// description of its board, the custom structure ESP-IDF leaves a place for there.
// A factory image also starts with 0xE9 (its bootloader's) but carries no app descriptor there, and
// written into an app slot it would only boot into a rollback.
namespace ota_image {

struct BoardDescription {
    uint32_t magic;
    char target[28]; // Board::target
};

constexpr size_t APP_DESC_OFFSET = 24 + 8;
constexpr size_t APP_DESC_SIZE = 256;
constexpr size_t BOARD_DESC_OFFSET = APP_DESC_OFFSET + APP_DESC_SIZE;
constexpr size_t HEAD_SIZE = BOARD_DESC_OFFSET + sizeof(BoardDescription);
constexpr uint8_t IMAGE_MAGIC = 0xE9;
constexpr uint32_t APP_DESC_MAGIC = 0xABCD5432;
constexpr uint32_t BOARD_DESC_MAGIC = 0x44425848; // "HXBD"

constexpr BoardDescription describe(const board::Board& board) {
    BoardDescription description {BOARD_DESC_MAGIC, {}};
    for (size_t i = 0; board.target[i]; ++i) description.target[i] = board.target[i];
    return description;
}

// Why the image that starts with `head` may not run on `board`, or nullptr. The boards give the same pins other parts,
// so another board's image could switch a supply it does not know of.
inline const char* refusal(const uint8_t* head, size_t len, const board::Board& board) {
    uint32_t appMagic = 0;
    if (len >= HEAD_SIZE) memcpy(&appMagic, head + APP_DESC_OFFSET, sizeof(appMagic));
    if (appMagic != APP_DESC_MAGIC || head[0] != IMAGE_MAGIC) return "Not an app image; factory images go in by USB";

    BoardDescription description;
    memcpy(&description, head + BOARD_DESC_OFFSET, sizeof(description));
    if (description.magic != BOARD_DESC_MAGIC)
        return board.takesUnnamedImages ? nullptr : "The image does not name the board it is for";
    return strncmp(description.target, board.target, sizeof(description.target)) ? "The image is for another board"
                                                                                 : nullptr;
}

} // namespace ota_image
