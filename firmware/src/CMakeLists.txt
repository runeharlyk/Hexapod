# Main component. Hand-written sources are listed explicitly (not globbed). Generated nanopb
# sources are globbed from platform_shared/, which firmware/scripts/compile_protos.py
# regenerates via the pre_build.py pre-script.
file(GLOB PROTO_SRCS "platform_shared/*.pb.c")

set(SRCS
    "main.cpp"
    "system_info.cpp"
    "request_handlers.cpp"
    "transport_setup.cpp"
    "features.cpp"
    "board_description.cpp"
    "filesystem.cpp"
    "wifi/wifi_idf.cpp"
    "wifi_service.cpp"
    "ap_service.cpp"
    "mdns_service.cpp"
    "communication/webserver.cpp"
    "communication/websocket.cpp"
    "communication/ble.cpp"
    "communication/espnow_adapter.cpp"
    "communication/serial_adapter.cpp"
    "www_mount.cpp"
    "power/bench.cpp"
    "power/current_log.cpp"
    "power/overload_alarm.cpp"
    "power/power_service.cpp"
    "../../submodules/nanopb/pb_encode.c"
    "../../submodules/nanopb/pb_decode.c"
    "../../submodules/nanopb/pb_common.c"
    "../vendor/vl53l5cx/vl53l5cx_api.c"
    "../vendor/vl53l5cx/platform.c"
    ${PROTO_SRCS}
)

set(COMPONENT_REQUIRES
    nvs_flash
    app_update
    espcoredump
    esp_partition
    esp_https_ota
    esp_http_client
    mbedtls
    esp_timer
    esp_wifi
    esp_netif
    esp_event
    esp_http_server
    esp_adc
    esp_driver_gpio
    esp_driver_gptimer
    esp_driver_i2c
    esp_driver_rmt
    esp_driver_usb_serial_jtag
    esp_driver_tsens
    esp_driver_uart
    espressif__cjson
    lwip
    joltwallet__littlefs
    espressif__mdns
    espressif__esp-dsp
    esp-nimble-cpp
    espressif__esp32-camera
)

idf_component_register(
    SRCS ${SRCS}
    INCLUDE_DIRS "../include" "platform_shared" "../../submodules/nanopb" "../vendor/vl53l5cx"
    REQUIRES ${COMPONENT_REQUIRES}
)

# Nothing refers to the board's description, so the linker is told to keep it.
target_link_libraries(${COMPONENT_LIB} INTERFACE "-u board_description")
