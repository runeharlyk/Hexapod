#pragma once

#include <driver/gpio.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/idf_additions.h>
#include <freertos/task.h>
#include <atomic>
#include <new>

#include <board.h>
#include <ground/look_stream.h>
#include <peripherals/i2c_bus.h>

// Where the VL53L5CX looks from, in mm in the body frame of docs/conventions.md, and how far below the front. The
// quarter turns are those of mapping::GroundMount.
#ifndef TOF_X_MM
#define TOF_X_MM 0
#endif
#ifndef TOF_Y_MM
#define TOF_Y_MM 117
#endif
#ifndef TOF_Z_MM
#define TOF_Z_MM 2
#endif
#ifndef TOF_DOWN_DEG
#define TOF_DOWN_DEG 25
#endif
#ifndef TOF_QUARTER_TURNS
#define TOF_QUARTER_TURNS 0
#endif

/**
 * The VL53L5CX on the camera's bus, with its enable pin. Never on the servos' bus, whose transfers must stay short.
 */
class GroundSensor {
  public:
    static constexpr int64_t PERIOD_US = Vl53l5cx<GroundSensor>::PERIOD_US;
    using Reading = Vl53l5cx<GroundSensor>::Reading;

    bool start() {
        constexpr board::I2cPins pins = board::BOARD.cameraBus;
        if (I2CBus::camera().open(static_cast<gpio_num_t>(pins.sda), static_cast<gpio_num_t>(pins.scl), 400000) !=
            ESP_OK)
            return false;
        // Low takes the sensor off the bus, and with it what a broken transfer left it in.
        gpio_set_direction(ENABLE, GPIO_MODE_OUTPUT);
        gpio_set_level(ENABLE, 0);
        wait(10);
        gpio_set_level(ENABLE, 1);
        wait(10);
        return _chip.start();
    }

    void stop() { _chip.stop(); }
    Reading poll(mapping::GroundLook &look) { return _chip.poll(look); }

    bool read(uint16_t reg, uint8_t *data, size_t size) {
        return I2CBus::camera().readReg16(ADDRESS, reg, data, size) == ESP_OK;
    }
    bool write(uint16_t reg, const uint8_t *data, size_t size) {
        return I2CBus::camera().writeReg16(ADDRESS, reg, data, size) == ESP_OK;
    }
    void wait(uint32_t ms) { vTaskDelay(pdMS_TO_TICKS(ms)); }

  private:
    static constexpr uint8_t ADDRESS = VL53L5CX_DEFAULT_I2C_ADDRESS >> 1;
    static constexpr gpio_num_t ENABLE = static_cast<gpio_num_t>(board::BOARD.tofEnable);

    Vl53l5cx<GroundSensor> _chip {*this};
};

/**
 * Reads the ground sensor on a task of its own while the robot maps, on core 0 and below the task that polls the
 * charger on the same bus. The task and its buffers are made in PSRAM when they are first wanted, so it must never
 * touch flash.
 */
class GroundService {
  public:
    static constexpr bool FITTED = board::BOARD.tofEnable >= 0;

    using OnLook = void (*)(const mapping::GroundLook &);

    explicit GroundService(OnLook onLook) : _onLook(onLook) {}

    // One caller at a time.
    void setMapping(bool mapping) {
        _mapping = mapping;
        if (mapping && !_task) make();
        if (_task) xTaskNotifyGive(_task);
    }

  private:
    static constexpr const char *TAG = "Ground";

    struct Reader {
        GroundSensor sensor;
        LookStream<GroundSensor, int64_t (*)()> stream {sensor, esp_timer_get_time};
    };

    void make() {
        if (!_reader) {
            void *memory = heap_caps_malloc(sizeof(Reader), MALLOC_CAP_SPIRAM);
            if (memory) _reader = new (memory) Reader;
        }
        if (!_reader ||
            xTaskCreatePinnedToCoreWithCaps(run, "ground", 4096, this, 2, &_task, 0, MALLOC_CAP_SPIRAM) != pdPASS)
            ESP_LOGE(TAG, "task not started");
    }

    static void run(void *self) { static_cast<GroundService *>(self)->loop(); }

    void loop() {
        using State = decltype(_reader->stream)::State;
        for (;;) {
            const bool wanted = _mapping;
            const State before = _reader->stream.state();
            const uint32_t restMs = _reader->stream.step(wanted, _onLook);
            const State now = _reader->stream.state();
            if (now != before) {
                if (now == State::LOOKING) ESP_LOGI(TAG, "the sensor looks");
                if (now == State::FAILED) ESP_LOGW(TAG, "the sensor does not answer");
            }
            ulTaskNotifyTake(pdTRUE, wanted ? pdMS_TO_TICKS(restMs) : portMAX_DELAY);
        }
    }

    const OnLook _onLook;
    Reader *_reader = nullptr;
    TaskHandle_t _task = nullptr;
    std::atomic<bool> _mapping {false};
};
