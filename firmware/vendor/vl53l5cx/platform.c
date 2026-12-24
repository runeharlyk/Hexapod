#include "platform.h"

uint8_t VL53L5CX_RdByte(VL53L5CX_Platform *platform, uint16_t reg, uint8_t *value) {
    return platform->read(platform->link, reg, value, 1);
}

uint8_t VL53L5CX_WrByte(VL53L5CX_Platform *platform, uint16_t reg, uint8_t value) {
    return platform->write(platform->link, reg, &value, 1);
}

uint8_t VL53L5CX_RdMulti(VL53L5CX_Platform *platform, uint16_t reg, uint8_t *values, uint32_t size) {
    return platform->read(platform->link, reg, values, size);
}

uint8_t VL53L5CX_WrMulti(VL53L5CX_Platform *platform, uint16_t reg, uint8_t *values, uint32_t size) {
    return platform->write(platform->link, reg, values, size);
}

void VL53L5CX_SwapBuffer(uint8_t *buffer, uint16_t size) {
    for (uint32_t i = 0; i < size; i += 4) {
        uint32_t word;
        memcpy(&word, buffer + i, 4);
        word = __builtin_bswap32(word);
        memcpy(buffer + i, &word, 4);
    }
}

uint8_t VL53L5CX_WaitMs(VL53L5CX_Platform *platform, uint32_t ms) {
    platform->wait(platform->link, ms);
    return 0;
}
