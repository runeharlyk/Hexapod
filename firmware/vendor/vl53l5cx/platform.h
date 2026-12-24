#pragma once

// What ST's driver asks of its host. The bus is whatever the caller puts into VL53L5CX_Platform
// (firmware/include/ground/vl53l5cx.h).

#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint16_t address; // the driver's own, unused: the bus knows it
    void *link;
    uint8_t (*read)(void *link, uint16_t reg, uint8_t *data, uint32_t size); // 0 when it went well, as the next one
    uint8_t (*write)(void *link, uint16_t reg, const uint8_t *data, uint32_t size);
    void (*wait)(void *link, uint32_t ms);
} VL53L5CX_Platform;

#define VL53L5CX_NB_TARGET_PER_ZONE 1U

// Each result left out saves its time on the bus. ST asks to keep the number of targets and their status.
#define VL53L5CX_DISABLE_AMBIENT_PER_SPAD
#define VL53L5CX_DISABLE_NB_SPADS_ENABLED
#define VL53L5CX_DISABLE_SIGNAL_PER_SPAD
#define VL53L5CX_DISABLE_RANGE_SIGMA_MM
#define VL53L5CX_DISABLE_REFLECTANCE_PERCENT
#define VL53L5CX_DISABLE_MOTION_INDICATOR

uint8_t VL53L5CX_RdByte(VL53L5CX_Platform *platform, uint16_t reg, uint8_t *value);
uint8_t VL53L5CX_WrByte(VL53L5CX_Platform *platform, uint16_t reg, uint8_t value);
uint8_t VL53L5CX_RdMulti(VL53L5CX_Platform *platform, uint16_t reg, uint8_t *values, uint32_t size);
uint8_t VL53L5CX_WrMulti(VL53L5CX_Platform *platform, uint16_t reg, uint8_t *values, uint32_t size);
void VL53L5CX_SwapBuffer(uint8_t *buffer, uint16_t size); // the bytes of each 32-bit word
uint8_t VL53L5CX_WaitMs(VL53L5CX_Platform *platform, uint32_t ms);

#ifdef __cplusplus
}
#endif
