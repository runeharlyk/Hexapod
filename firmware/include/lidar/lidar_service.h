#pragma once

#include <driver/gpio.h>
#include <driver/uart.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/idf_additions.h>
#include <freertos/task.h>
#include <atomic>
#include <new>

#include <lidar/scan_stream.h>

// The pin beside 5V on the Freenove board's header; neither the camera nor the I2C bus uses it.
#ifndef LIDAR_RX_PIN
#define LIDAR_RX_PIN 14
#endif

// The body angle that the arrow on the lidar points to, its own zero: at 90 the arrow points to the robot's front.
#ifndef LIDAR_MOUNTING_DEG
#define LIDAR_MOUNTING_DEG 90
#endif

class LidarUart {
  public:
    bool open() {
        uart_config_t config = {};
        config.baud_rate = ld500::BAUD;
        config.data_bits = UART_DATA_8_BITS;
        config.parity = UART_PARITY_DISABLE;
        config.stop_bits = UART_STOP_BITS_1;
        config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
        config.source_clk = UART_SCLK_DEFAULT;
        esp_err_t err = uart_driver_install(PORT, RX_BUFFER, 0, 0, nullptr, 0);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "UART not opened: %s", esp_err_to_name(err));
            return false;
        }
        err = uart_param_config(PORT, &config);
        if (err == ESP_OK)
            err = uart_set_pin(PORT, UART_PIN_NO_CHANGE, LIDAR_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "UART not set up: %s", esp_err_to_name(err));
            close();
            return false;
        }
        ESP_LOGI(TAG, "reading the lidar on GPIO %d; internal RAM free %u, largest DMA block %u", LIDAR_RX_PIN,
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_DMA));
        return true;
    }

    void close() { uart_driver_delete(PORT); }

    size_t read(uint8_t *bytes, size_t capacity) {
        const int length = uart_read_bytes(PORT, bytes, capacity, pdMS_TO_TICKS(20));
        return length > 0 ? length : 0;
    }

    uint64_t nowUs() const { return esp_timer_get_time(); }

  private:
    static constexpr const char *TAG = "Lidar";
    static constexpr uart_port_t PORT = UART_NUM_1; // the console holds UART_NUM_0
    static constexpr int RX_BUFFER = 2048;          // 89 ms of the stream, for a send that waits
};

/**
 * Reads the lidar and sends its scans on a task of its own, on core 0 so that neither the UART's interrupts nor the
 * encoding touches the control loop's core. Its stack and its buffers lie in PSRAM, so it must never touch flash.
 */
class LidarService {
  public:
    using Send = void (*)(const socket_message_LidarScan &);
    using OnPacket = void (*)(const ld500::Packet &, int64_t arrivalUs);

    void begin(Send send, OnPacket onPacket) {
        _send = send;
        _onPacket = onPacket;
        void *memory = heap_caps_malloc(sizeof(Reader), MALLOC_CAP_SPIRAM);
        if (memory) _reader = new (memory) Reader;
        if (!_reader ||
            xTaskCreatePinnedToCoreWithCaps(run, "lidar", 4096, this, 3, &_task, 0, MALLOC_CAP_SPIRAM) != pdPASS)
            ESP_LOGE("Lidar", "task not started");
    }

    // From any task, as the first client subscribes and the last leaves.
    void setListening(bool listening) {
        _listening = listening;
        wake();
    }

    // From any task: whether the robot's own mapping takes the packets.
    void setMapping(bool mapping) {
        _mapping = mapping;
        wake();
    }

  private:
    struct Reader {
        LidarUart uart;
        ScanStream<LidarUart> stream {uart, LIDAR_MOUNTING_DEG * 100};
    };

    void wake() {
        if (_task) xTaskNotifyGive(_task);
    }

    static void run(void *self) { static_cast<LidarService *>(self)->loop(); }

    void loop() {
        for (;;) {
            const bool sends = _listening, reads = sends || _mapping;
            const bool ok = _reader->stream.step(
                reads,
                [&](const socket_message_LidarScan &scan) {
                    if (sends) _send(scan);
                },
                _onPacket);
            if (!reads)
                ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            else if (!ok)
                vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }

    Send _send = nullptr;
    OnPacket _onPacket = nullptr;
    Reader *_reader = nullptr;
    TaskHandle_t _task = nullptr;
    std::atomic<bool> _listening {false}, _mapping {false};
};
