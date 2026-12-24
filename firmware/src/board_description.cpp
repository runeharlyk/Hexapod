#include <esp_app_desc.h>
#include <ota_image.h>

static_assert(sizeof(esp_app_desc_t) == ota_image::APP_DESC_SIZE);

// The linker puts this section right behind esp_app_desc_t (ESP-IDF, "Adding a Custom Structure to an Application").
extern "C" {
extern const ota_image::BoardDescription board_description;
constinit const __attribute__((used, section(".rodata_custom_desc"))) ota_image::BoardDescription board_description =
    ota_image::describe(board::BOARD);
}
